###
#  Copyright (C) 2023 - Innovusion Inc.
#
#  All Rights Reserved.
#
#  $Id$
##

.PHONY: all clean


all:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	@$(eval PYBIND11_INCLUDEDIR := $(shell python3 -m pybind11 --cmakedir))
	mkdir -p build
	cd build && cmake .. -DCMAKE_PREFIX_PATH=$(PYBIND11_INCLUDEDIR) -DCMAKE_BUILD_TYPE=Release && make -j$(JOBS)
	rm -rf build

debug:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	mkdir -p build
	cd build && cmake .. -DCMAKE_PREFIX_PATH=$(PYBIND11_INCLUDEDIR) -DCMAKE_BUILD_TYPE=Debug && make -j$(JOBS)
	rm -rf build

arm_cross:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	mkdir -p build
	cd build && cmake .. -DCMAKE_PREFIX_PATH=$(PYBIND11_INCLUDEDIR) -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=../cmake/aarch64-toolchain.cmake && make -j$(JOBS)
	rm -rf build

clean:
	rm -rf build
	rm -rf *.so
