# PX4 SITL from the pinned fork in third_party/. JOBS is capped so a build leaves the machine usable.
JOBS ?= 2
PX4 := third_party/PX4-Autopilot

.PHONY: sitl-check sitl-setup sitl sitl-run

sitl-check:
	python3 ci/scripts/check_sitl_env.py

sitl-setup:
	git submodule update --init --recursive $(PX4)

sitl: sitl-check sitl-setup
	CMAKE_BUILD_PARALLEL_LEVEL=$(JOBS) $(MAKE) -C $(PX4) j=$(JOBS) px4_sitl_default

sitl-run: sitl
	HEADLESS=1 CMAKE_BUILD_PARALLEL_LEVEL=$(JOBS) $(MAKE) -C $(PX4) j=$(JOBS) px4_sitl gz_x500
