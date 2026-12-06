# Shortcuts. Firmware targets need ESP-IDF in the shell:  . ~/esp/esp-idf/export.sh
# PORT is optional (idf.py finds the board); e.g. make flash PORT=/dev/ttyACM0
PORT ?=
P := $(if $(PORT),-p $(PORT),)
PY ?= python3

.PHONY: help test build flash monitor menuconfig viewer clean

help:
	@echo "make test        host tests (no hardware, no ESP-IDF)"
	@echo "make build       build the firmware"
	@echo "make flash       build, flash and open the serial monitor (Ctrl+] to leave)"
	@echo "make menuconfig  board, camera mounting, FC UART, debug Wi-Fi"
	@echo "make viewer      live view over USB (close the monitor first)"
	@echo "make clean       remove build outputs"

test:
	host/run_tests.sh

build:
	idf.py build

flash:
	idf.py $(P) build flash monitor

monitor:
	idf.py $(P) monitor

menuconfig:
	idf.py menuconfig

viewer:
	$(PY) host/viewer.py $(if $(PORT),--port $(PORT),)

clean:
	rm -rf build host/build
