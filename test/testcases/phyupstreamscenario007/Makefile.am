harness_dir=$(top_srcdir)/test/harness/phyupstreamscenario
harness_cmd=phyupstreamscenario
harness_exe=$(harness_dir)/$(harness_cmd)
harness_bin_deps=$(harness_exe) $(top_srcdir)/src/libemane/.libs/libemane.so
harness_schema=phyupstreamscenario.xsd

testcase_inputs=     \
 phyupstreamscenario.xml     

EXTRA_DIST=           \
 $(testcase_inputs)   \
 testcase-target.txt

all-local: testcase-output.txt
	@diff -q testcase-output.txt testcase-target.txt > /dev/null 2>&1

plugin_dir=$(top_builddir)/src/models/propagation/logdistance/.libs

testcase-output.txt: $(testcase_inputs) $(harness_bin_deps) $(plugin_dir)/libpropagationmodellogdistance.so
	LD_LIBRARY_PATH=$(plugin_dir) $(harness_exe) \
    --schema $(harness_dir)/$(harness_schema) \
    phyupstreamscenario.xml > testcase-output.txt 2>&1

clean-local:
	rm -f testcase-output.txt
