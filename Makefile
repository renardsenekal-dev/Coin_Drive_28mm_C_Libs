# BDC_VSD_28mm host library.
#
#   make            build the static library and run the tests
#   make hardware   build the real-drive test (needs /dev/ttyUSB0)
#   make example    build the POSIX example
#   make size       report the library's code size

CC       ?= cc
AR       ?= ar
CFLAGS   ?= -std=c99 -Wall -Wextra -Werror -O2
CPPFLAGS += -Iinclude
LDFLAGS  ?=

BUILD := build
LIB   := $(BUILD)/libbdc_vsd.a
OBJ   := $(BUILD)/bdc_vsd.o

.PHONY: all lib test hardware example size clean

all: lib test

lib: $(LIB)

$(BUILD):
	mkdir -p $(BUILD)

$(OBJ): src/bdc_vsd.c include/bdc_vsd.h include/bdc_regs.h | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(LIB): $(OBJ)
	$(AR) rcs $@ $^

$(BUILD)/test_mock: tests/test_mock.c $(LIB)
	$(CC) $(CFLAGS) $(CPPFLAGS) $< $(LIB) $(LDFLAGS) -o $@

$(BUILD)/test_hardware: tests/test_hardware.c $(LIB)
	$(CC) $(CFLAGS) $(CPPFLAGS) $< $(LIB) $(LDFLAGS) -o $@

$(BUILD)/example_posix: examples/example_posix.c $(LIB)
	$(CC) $(CFLAGS) $(CPPFLAGS) $< $(LIB) $(LDFLAGS) -o $@

test: $(BUILD)/test_mock
	@echo
	@./$(BUILD)/test_mock

hardware: $(BUILD)/test_hardware

example: $(BUILD)/example_posix

size: $(LIB)
	@size $(LIB)

clean:
	rm -rf $(BUILD)
