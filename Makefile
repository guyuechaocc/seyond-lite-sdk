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
	mkdir -p build
	cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(JOBS)
	rm -rf build

debug:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	mkdir -p build
	cd build && cmake .. -DCMAKE_BUILD_TYPE=Debug && make -j$(JOBS)
	rm -rf build

pcl_tool:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	mkdir -p build
	cd build && cmake .. -DCMAKE_BUILD_TYPE=Debug -DBUILD_PCL_TOOL=ON && make -j$(JOBS)
	rm -rf build

pcap:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	mkdir -p build
	cd build && cmake .. -DCMAKE_BUILD_TYPE=Release -DENABLE_PCAP_SOURCE=ON && make -j$(JOBS)
	rm -rf build

cuda:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	mkdir -p build
	cd build && cmake .. -DCMAKE_BUILD_TYPE=Release -DENABLE_CUDA=ON && make -j$(JOBS)
	rm -rf build

arm_cross:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	mkdir -p build
	cd build && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64-toolchain.cmake && make -j$(JOBS)
	rm -rf build

mingw64:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	mkdir -p build
	cd build && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=cmake/mingw64-toolchain.cmake && make -j$(JOBS)
	rm -rf build

qnx:
	@$(eval JOBS := $(shell echo $(MAKEFLAGS) | grep -o '\-j[[:digit:]]\+' | sed 's/-j//'))
	@$(if $(JOBS), , $(eval JOBS := 4))
	@$(eval MAKEFLAGS = "")
	@export QNX_HOST="/opt/qos222/host/linux/x86_64"; \
	export QNX_TARGET="/opt/qos222/target/qnx7"; \
	export QNX_COMPILER_PREFIX="aarch64-unknown-nto-qnx7.1.0"; \
	export PATH=$$QNX_HOST/usr/bin:/bin:$$PATH; \
	mkdir -p build; \
	cd build && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=cmake/qnx-toolchain.cmake && make -j$(JOBS); \
	rm -rf build

clean:
	rm -rf build
	rm -rf example/demo
	rm -rf tool/pcl_viewer tool/pcl_pcd_saver tool/pcd_saver tool/raw_recorder tool/packet_monitor
	rm -rf example/*.exe tool/*.exe
