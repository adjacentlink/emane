lib_LTLIBRARIES = libpropagationmodellogdistance.la

libpropagationmodellogdistance_la_CPPFLAGS= \
 -I@top_srcdir@/include                     \
 -I@top_srcdir@/src/libemane                \
 $(AM_CPPFLAGS)                             \
 $(libemane_CFLAGS)

libpropagationmodellogdistance_la_LIBADD=     \
 @top_srcdir@/src/libemane/.libs/libemane.la

libpropagationmodellogdistance_la_LDFLAGS= \
 $(AM_LDFLAGS)                             \
 -avoid-version

libpropagationmodellogdistance_la_SOURCES = \
 logdistancepropagationmodel.cc
