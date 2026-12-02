# Build settings for SIM_rpod (Trick + JEOD).
#
# Build with the trickified JEOD library (compiled once, shared by builds):
#   source ../../env.sh && trick-CP TRICKIFIED=1
# Rebuild after the first build:
#   make TRICKIFIED=1

RPOD_ROOT := $(realpath $(CURDIR)/../..)

ifndef JEOD_HOME
$(error JEOD_HOME is not set: source $(RPOD_ROOT)/env.sh first)
endif

include $(JEOD_HOME)/bin/jeod/generic_S_overrides.mk

# Our models (included as "rpod/...").
TRICK_CFLAGS   += -I$(RPOD_ROOT)/sim/models
TRICK_CXXFLAGS += -I$(RPOD_ROOT)/sim/models -std=c++17 -O2 -g

# The SimLink bridge compiles the cFS ICD header unchanged; it needs OSAL's
# common_types.h, which the shim provides. Neither directory holds anything
# Trick should generate I/O code for.
TRICK_CXXFLAGS += -I$(RPOD_ROOT)/sim/models/rpod/simlink/shim -I$(RPOD_ROOT)/cFS/apps/sim_io/fsw/inc
TRICK_ICG_EXCLUDE  += $(RPOD_ROOT)/sim/models/rpod/simlink/shim:$(RPOD_ROOT)/cFS/apps/sim_io/fsw/inc
TRICK_SWIG_EXCLUDE += $(RPOD_ROOT)/sim/models/rpod/simlink/shim:$(RPOD_ROOT)/cFS/apps/sim_io/fsw/inc
