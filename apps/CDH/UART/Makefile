ifeq ($(OS),Windows_NT)
SYS_PYTHON := python
else
SYS_PYTHON := python3
endif

GITROOT := $(shell git rev-parse --show-toplevel)
APPPATH := $(shell git rev-parse --show-prefix)

# BENCH/TEST ONLY: CDH plus the UART link. Logs stay on RTT, so there is no build-sim target
# (LOG_UART=1 would put the log console on the UART used by the link).

all: build

build:
	$(MAKE) -C $(GITROOT) build APP=$(APPPATH)

test:
	cmake -S tests -B $(GITROOT)/build/uart-host-tests
	cmake --build $(GITROOT)/build/uart-host-tests
	ctest --test-dir $(GITROOT)/build/uart-host-tests --output-on-failure

gdb:
	$(MAKE) -C $(GITROOT) gdb BUILD=build/$(APPPATH)

flash:
	$(MAKE) -C $(GITROOT) flash BUILD=build/$(APPPATH)

debug:
	$(MAKE) -C $(GITROOT) debug BUILD=build/$(APPPATH)

listen:
	$(MAKE) -C $(GITROOT) listen

clean:
	$(MAKE) -C $(GITROOT) clean

help:
	@echo make help ........ print this help message
	@echo make build ....... build CDH plus the UART link for hardware
	@echo make test ........ build and run the host-side packet parser tests
	@echo make flash ....... flashes binary to board
	@echo make debug ....... launches OpenOCD server to connect to board
	@echo make gdb ......... launches GDB client to debug board
	@echo make listen ...... launches TCP client to view RTT debug logs
	@echo make clean ....... removes build files and binaries

.PHONY: all build test debug flash gdb listen clean help
