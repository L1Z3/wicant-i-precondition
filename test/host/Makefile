# Host-side tests: compile hardware-independent firmware sources against stub
# ESP-IDF headers and drive them with a fake clock. No ESP-IDF or hardware is
# needed.
#
#   make          build and run every test
#   make build    compile only
#   make clean
#
# Adding a test: drop test_<name>.c in this directory; it is discovered
# automatically, built as its own binary, and run by `make`. See README.md.
#
# The precondition and beep suites are also built with -DCAN_BUS_COUNT=1
# (see SINGLE_BUS_BINS below) so the v300/single-bus preprocessor branches are
# exercised rather than merely compiled out.
#
# Firmware sources under test are copied into build/src first: for quoted
# #includes the compiler searches the including file's own directory before
# any -I path, so compiling them in place inside main/ would pick up the real
# ESP-IDF headers there (can.h, config_server.h, ...) instead of the stubs.

MAIN := ../../main

# firmware files tests compile against (copied into build/src)
FW_FILES := utf8_utf16_converter.c utf8_utf16_converter.h hsm.c hsm.h beep.c beep.h \
	isotp_tx.c isotp_tx.h track_popup.c track_popup.h \
	precondition.c precondition.h climate.c climate.h remote_command.c remote_command.h remote_pin.c remote_pin.h remote_http.c remote_http.h \
	dev_status.h comm_server.h types.h wifi_network.h ble.h sleep_mode.h autopid.h wc_mdns.h \
	persistent_settings.c persistent_settings.h \
	slcan.c slcan.h
# firmware sources linked into every test binary (tests that #include a
# source instead, for introspection, don't list it here)
LINK_SRCS := build/src/hsm.c

CC ?= cc
CFLAGS ?= -std=gnu17 -Wall -Wextra -Wno-unused-parameter -g -pthread
CPPFLAGS += -Istubs -Isupport -Ibuild/src

# every test_*.c, plus single-bus builds of the precondition and beep suites
# so their CAN_BUS_COUNT fallbacks run in CI. The climate suite is also built
# with the EB-FD controller macros: the remote commands must be compiled in
# there even though HW_HAS_MCP2515 is 0.
SINGLE_BUS_BINS := build/test_precondition_1bus build/test_beep_single_bus
EBFD_BINS := build/test_climate_ebfd
TEST_BINS := $(patsubst %.c,build/%,$(wildcard test_*.c)) $(SINGLE_BUS_BINS) $(EBFD_BINS)
FW_COPIES := $(addprefix build/src/,$(FW_FILES))
HEADERS := $(wildcard stubs/*.h stubs/*/*.h support/*.h)

# config_server.c needs the real config_server.h (device_config_t) but the other
# firmware sources must keep seeing stubs/config_server.h, so it is compiled
# from its own copy directory with the real header next to it.
CONFIG_SERVER_DIR := build/config_server
CONFIG_SERVER_COPIES := $(CONFIG_SERVER_DIR)/config_server.c $(CONFIG_SERVER_DIR)/config_server.h

.PHONY: all build run clean

all: run

build: $(TEST_BINS)

run: $(TEST_BINS)
	@rc=0; \
	for t in $(TEST_BINS); do \
		echo "=== $$t"; \
		./$$t || rc=1; \
	done; \
	exit $$rc

build/src/%: $(MAIN)/% | build/src
	cp $< $@

build/src:
	mkdir -p build/src

$(CONFIG_SERVER_DIR)/%: $(MAIN)/% | $(CONFIG_SERVER_DIR)
	cp $< $@

$(CONFIG_SERVER_DIR):
	mkdir -p $(CONFIG_SERVER_DIR)

build/test_beep_single_bus: test_beep.c $(FW_COPIES) $(HEADERS) | build/src
	$(CC) $(CFLAGS) $(CPPFLAGS) -DCAN_BUS_COUNT=1 -o $@ $<

build/test_%: test_%.c $(FW_COPIES) $(HEADERS) | build/src
	$(CC) $(CFLAGS) $(CPPFLAGS) -DEXPECT_CAN_BUS_COUNT=2 -o $@ $< $(LINK_SRCS) \
		$(if $(filter test_isotp_tx.c test_track_popup.c,$<),build/src/isotp_tx.c) \
		$(if $(filter test_track_popup.c,$<),build/src/utf8_utf16_converter.c) \
		$(if $(filter test_precondition.c test_climate.c,$<),build/src/climate.c)

# Explicit rule, so it wins over the build/test_% pattern above: the same suite
# with the one-bus board's CAN_BUS_COUNT. The stub in stubs/can.h is #ifndef'd
# so this -D takes effect.
build/test_precondition_1bus: test_precondition.c $(FW_COPIES) $(HEADERS) | build/src
	$(CC) $(CFLAGS) $(CPPFLAGS) -DCAN_BUS_COUNT=1 -DEXPECT_CAN_BUS_COUNT=1 -o $@ $< $(LINK_SRCS) \
		build/src/climate.c

# The same climate suite with the EB-FD controller macros. The remote commands
# need a second CAN bus, not specifically an MCP2515; this build catches a
# regression where the EB-FD silently gets the single-bus stubs.
build/test_climate_ebfd: test_climate.c $(FW_COPIES) $(HEADERS) | build/src
	$(CC) $(CFLAGS) $(CPPFLAGS) -DCAN_BUS_COUNT=2 -DHW_HAS_MCP2515=0 -DHW_HAS_MCP2518FD=1 \
		-o $@ $< $(LINK_SRCS) build/src/climate.c

clean:
	rm -rf build

# config_server.c is included by the test to reach the static handlers. Only
# the tested handlers survive --gc-sections, so the rest of the 4k-line file
# does not pull in every firmware dependency.
build/test_config_server: test_config_server.c $(FW_COPIES) $(HEADERS) $(CONFIG_SERVER_COPIES) | build/src
	$(CC) $(CFLAGS) $(CPPFLAGS) -ffunction-sections -fdata-sections -Wl,--gc-sections \
		-DEXPECT_CAN_BUS_COUNT=2 -o $@ $< $(LINK_SRCS)
