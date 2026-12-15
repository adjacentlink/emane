# Copyright © 2026 Eric Parsonage
"""Behavioural tests for ControlPortClient.

Every test talks to a throwaway listener on the loopback interface in this
process, so no emane needs to be running. Descriptor accounting reads
/proc/self/fd directly rather than trusting the client's own bookkeeping.
"""

import errno
import os
import resource
import socket
import struct
import threading
import unittest
from unittest import mock

from google.protobuf.message import DecodeError

from emane.shell import remotecontrolportapi_pb2 as api
from emane.shell.controlportclient import ControlPortClient
from emane.shell.controlportexception import ControlPortException

FRAME = struct.Struct("!I")
WAIT = 5.0


def open_fds():
    return {int(name) for name in os.listdir("/proc/self/fd")}


def ensure_fd_headroom(test, needed):
    """Raise the soft descriptor limit so numbers above 1024 can be reached.

    The soft limit may be raised as far as the hard limit without privilege,
    so a stock 1024 soft limit is no reason to skip the high-fd tests."""
    soft, hard = resource.getrlimit(resource.RLIMIT_NOFILE)
    if soft >= needed:
        return
    if hard != resource.RLIM_INFINITY and hard < needed:
        test.skipTest(f"hard RLIMIT_NOFILE is {hard}; need {needed}")
    resource.setrlimit(resource.RLIMIT_NOFILE, (needed, hard))
    test.addCleanup(resource.setrlimit, resource.RLIMIT_NOFILE, (soft, hard))


def recv_exact(conn, count):
    data = b""
    while len(data) < count:
        chunk = conn.recv(count - len(data))
        if not chunk:
            raise ConnectionError("peer closed mid-frame")
        data += chunk
    return data


def read_request(conn):
    (length,) = FRAME.unpack(recv_exact(conn, FRAME.size))
    request = api.Request()
    request.ParseFromString(recv_exact(conn, length))
    return request


def send_frame(conn, payload):
    conn.sendall(FRAME.pack(len(payload)) + payload)


# Connection handlers. Each runs on its own thread with the accepted socket.

def hold_open(conn):
    """Stay connected and never answer."""


def close_after_request(conn):
    """Clean EOF: the request is consumed, so close() sends FIN, not RST."""
    read_request(conn)
    conn.close()


def reset_after_request(conn):
    """Abortive close: zero linger makes close() send RST, and the client's
    recv() raises ConnectionResetError inside the reader thread."""
    read_request(conn)
    conn.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
    conn.close()


def close_after_two_requests(conn):
    """Clean EOF once two callers are parked, so both must be woken."""
    read_request(conn)
    read_request(conn)
    conn.close()


def reply_garbage(conn):
    """Answer the first request with a frame protobuf cannot decode."""
    read_request(conn)
    send_frame(conn, b"\xff\xff\xff\xff")


def reply_empty_manifest(conn):
    """Answer the first request with a well-formed, empty manifest."""
    request = read_request(conn)
    response = api.Response()
    response.sequence = 1
    response.reference = request.sequence
    response.type = api.Response.TYPE_RESPONSE_QUERY
    response.query.type = api.TYPE_QUERY_MANIFEST
    response.query.manifest.SetInParent()
    send_frame(conn, response.SerializeToString())


class Listener:
    def __init__(self, handler):
        self.handler = handler
        self.accepted = []
        self.sock = socket.socket()
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(8)
        self.host, self.port = self.sock.getsockname()
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        while True:
            try:
                conn, _ = self.sock.accept()
            except OSError:
                return
            self.accepted.append(conn)
            threading.Thread(target=self.handler, args=(conn,), daemon=True).start()

    def stop(self):
        # shutdown() wakes an accept() blocked on the other thread; close()
        # alone leaves it sleeping until join() gives up.
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()
        self.thread.join(WAIT)
        for conn in self.accepted:
            conn.close()


class Call:
    """Run one client call on a worker thread so a hang becomes a timeout."""

    def __init__(self, fn):
        self.result = None
        self.error = None
        self.thread = threading.Thread(target=self._run, args=(fn,), daemon=True)
        self.thread.start()

    def _run(self, fn):
        try:
            self.result = fn()
        except Exception as exc:  # noqa: BLE001 - recorded for the test to inspect
            self.error = exc

    def finished(self):
        self.thread.join(WAIT)
        return not self.thread.is_alive()


class ControlPortClientTests(unittest.TestCase):
    def setUp(self):
        # Exceptions that escape the reader thread are reported here rather
        # than printed, so a test can assert on them.
        self.thread_errors = []
        original = threading.excepthook
        threading.excepthook = lambda args: self.thread_errors.append(args.exc_type)
        self.addCleanup(setattr, threading, "excepthook", original)

    def connect(self, handler, **kwargs):
        listener = Listener(handler)
        self.addCleanup(listener.stop)
        client = ControlPortClient(listener.host, listener.port, **kwargs)
        self.addCleanup(client.stop)
        return listener, client

    def test_stop_releases_every_descriptor(self):
        listener = Listener(hold_open)
        self.addCleanup(listener.stop)
        before = open_fds()
        client = ControlPortClient(listener.host, listener.port)
        self.addCleanup(client.stop)
        self.assertGreaterEqual(len(open_fds() - before), 3,
                                "socket and both pipe ends")
        stopped = Call(client.stop)
        self.assertTrue(stopped.finished(), "stop() hung")
        client.stop()  # a second stop is a no-op, not EBADF
        listener.stop()  # release the server side of the connection too
        self.assertEqual(open_fds() - before, set())
        self.assertFalse(client._thread.is_alive())

    def assert_waiter_released(self, handler, reader_error=None):
        # Whatever kills the reader must still be reported from that thread;
        # the point under test is that it no longer strands the caller.
        fired = threading.Event()
        listener, client = self.connect(handler, disconnect=fired.set)
        call = Call(client.getManifest)
        self.assertTrue(call.finished(),
                        "getManifest() is still blocked after the reader died")
        self.assertIsInstance(call.error, ControlPortException)
        self.assertTrue(fired.wait(WAIT), "disconnect callback never ran")
        client._thread.join(WAIT)
        self.assertFalse(client._thread.is_alive())
        self.assertFalse(client._connected)
        self.assertEqual(self.thread_errors,
                         [reader_error] if reader_error else [])

    def test_clean_close_releases_waiter(self):
        self.assert_waiter_released(close_after_request)

    def test_connection_reset_releases_waiter(self):
        self.assert_waiter_released(reset_after_request,
                                    reader_error=ConnectionResetError)

    def test_undecodable_reply_releases_waiter(self):
        self.assert_waiter_released(reply_garbage, reader_error=DecodeError)

    def test_every_parked_waiter_is_woken(self):
        listener, client = self.connect(close_after_two_requests)
        first = Call(client.getManifest)
        second = Call(client.getManifest)
        self.assertTrue(first.finished() and second.finished(),
                        "a parked caller was never woken")
        self.assertIsInstance(first.error, ControlPortException)
        self.assertIsInstance(second.error, ControlPortException)

    def test_send_failure_releases_lock_and_stop(self):
        listener, client = self.connect(hold_open)
        failure = BrokenPipeError(errno.EPIPE, "Broken pipe")
        with mock.patch.object(socket.socket, "send", side_effect=failure):
            call = Call(client.getManifest)
            self.assertTrue(call.finished(), "getManifest() hung after send failed")
        self.assertFalse(client._lock.locked(), "lock leaked by the failed send")
        self.assertIsInstance(call.error, ControlPortException)
        self.assertIs(call.error.__cause__, failure)
        stopped = Call(client.stop)
        self.assertTrue(stopped.finished(), "stop() blocked behind the leaked lock")
        self.assertFalse(client._thread.is_alive())

    def test_round_trip_above_fd_setsize(self):
        ensure_fd_headroom(self, 1600)
        devnull = os.open(os.devnull, os.O_RDONLY)
        spare = [os.dup(devnull) for _ in range(1100)]
        self.addCleanup(lambda: [os.close(fd) for fd in spare + [devnull]])
        listener, client = self.connect(reply_empty_manifest)
        self.assertGreaterEqual(client._sock.fileno(), 1024)
        call = Call(client.getManifest)
        self.assertTrue(call.finished(), "reader never delivered the reply")
        self.assertIsNone(call.error)
        self.assertEqual(call.result, {})


if __name__ == "__main__":
    unittest.main()
