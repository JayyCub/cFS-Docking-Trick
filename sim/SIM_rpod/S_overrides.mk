# SPDX-License-Identifier: Apache-2.0
# Build settings for SIM_rpod (Trick + JEOD).
#
# Build with sim/build.sh, which sources scripts/env.sh and builds against the
# trickified JEOD library (compiled once, shared by builds). It runs
# trick-CP TRICKIFIED=1, and switches to a clean build by itself when a
# header or this file changed (see the note in build.sh).

RPOD_ROOT := $(realpath $(CURDIR)/../..)

ifndef JEOD_HOME
$(error JEOD_HOME is not set: source $(RPOD_ROOT)/scripts/env.sh first)
endif

include $(JEOD_HOME)/bin/jeod/generic_S_overrides.mk

# Our models (included as "rpod/...").
TRICK_CFLAGS   += -I$(RPOD_ROOT)/sim/models
TRICK_CXXFLAGS += -I$(RPOD_ROOT)/sim/models -std=c++17 -O2 -g

# The SimLink bridge compiles the cFS ICD header unchanged; it needs OSAL's
# common_types.h, which the shim provides. Neither directory holds anything
# Trick should generate I/O code for.
TRICK_CXXFLAGS += -I$(RPOD_ROOT)/sim/models/rpod/simlink/shim -I$(RPOD_ROOT)/fsw/apps/sim_io/fsw/inc
TRICK_ICG_EXCLUDE  += $(RPOD_ROOT)/sim/models/rpod/simlink/shim:$(RPOD_ROOT)/fsw/apps/sim_io/fsw/inc
TRICK_SWIG_EXCLUDE += $(RPOD_ROOT)/sim/models/rpod/simlink/shim:$(RPOD_ROOT)/fsw/apps/sim_io/fsw/inc
