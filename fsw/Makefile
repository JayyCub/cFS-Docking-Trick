#
# RPOD flight software: build wrapper around the NASA cFE CMake mission build
#
#   make                 build and install the flight build into build/exe
#   make prep            (re)configure only
#   make unit-test       build with unit tests into build-ut/ and run them
#   make clean           clean the flight build
#   make distclean       delete build/ and build-ut/
#
# Run it inside the cFS container (../scripts/cfs-dev.sh make), which has the
# Linux toolchain. The flight executable is build/exe/cpu1/core-cpu1, started
# from that directory so it finds cf/ (tables) and its startup script.
#
# Options (make VAR=value):
#   BUILDTYPE   debug (default) or release
#   O           build directory (default build)
#

BUILDTYPE ?= debug
UT        ?= FALSE
O         ?= build

PREP_OPTS := -DMISSIONCONFIG=rpod \
             -DSIMULATION=native \
             -DCFE_EDS_ENABLED=OFF \
             -DENABLE_UNIT_TESTS=$(UT) \
             -DCMAKE_BUILD_TYPE=$(BUILDTYPE) \
             -DCMAKE_INSTALL_PREFIX=/exe \
             -DCMAKE_EXPORT_COMPILE_COMMANDS=TRUE

.PHONY: all install compile prep reconfigure unit-test clean distclean

all: install

# Re-run CMake when the options change or the build tree does not exist yet.
prep:
	@mkdir -p "$(O)"
	@if [ ! -f "$(O)/CMakeCache.txt" ] || [ "$$(cat "$(O)/.prep" 2>/dev/null)" != "$(PREP_OPTS)" ]; then \
		echo "cmake $(PREP_OPTS)"; \
		cmake $(PREP_OPTS) -S "$(CURDIR)/cfe" -B "$(O)" && echo "$(PREP_OPTS)" > "$(O)/.prep"; \
	fi

compile: reconfigure
	$(MAKE) --no-print-directory -C "$(O)" mission-all

# cFE's mission build re-runs CMake in each sub-build when its inputs changed,
# and two parallel targets can start that at once and collide. Bring every
# build tree up to date serially first; the parallel build then finds nothing
# to reconfigure.
reconfigure: prep
	@$(MAKE) --no-print-directory -C "$(O)" cmake_check_build_system
	@for d in "$(O)"/native/*/; do \
		[ -f "$$d/Makefile" ] && $(MAKE) --no-print-directory -C "$$d" cmake_check_build_system; \
	done; true

install: reconfigure
	$(MAKE) --no-print-directory -C "$(O)" DESTDIR="$(CURDIR)/$(O)" mission-install

# Unit tests get their own build tree so the flight build never carries test code.
unit-test:
	$(MAKE) --no-print-directory O=build-ut UT=TRUE install
	cd build-ut/native/default_cpu1 && ctest --output-on-failure

clean:
	-$(MAKE) --no-print-directory -C "$(O)" mission-clean

distclean:
	rm -rf build build-ut
