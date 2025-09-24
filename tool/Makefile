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

clean:
	rm -rf build
	rm -rf pcl_viewer pcd_saver raw_recorder packet_monitor
