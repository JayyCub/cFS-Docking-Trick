# SPDX-License-Identifier: Apache-2.0
##################################################################
#
# SIM_IO unit test build recipe (NASA UT-Assert coverage tests).
# Invoked from the parent directory when unit tests are enabled.
#
# Tests are named coverage-sim_io-<unit>:
#   sim_io_link  sim_io_link.c alone (rx task and frame checking, tx socket,
#                THRUSTER_CMD framing); SIM_IO_Data comes from a stub
#   sim_io       sim_io.c with the real sim_io_link.c: the app is driven
#                through SIM_IO_Main (init, table validation, commands, HK)
#
##################################################################

add_cfe_coverage_stubs("sim_io_internal"
  utilities/sim_io_test_utils.c
)

target_link_libraries(coverage-sim_io_internal-stubs ut_core_api_stubs ut_assert)

target_include_directories(coverage-sim_io_internal-stubs PUBLIC utilities)
target_include_directories(coverage-sim_io_internal-stubs PUBLIC ../fsw/inc)
target_include_directories(coverage-sim_io_internal-stubs PUBLIC ../fsw/src)

# The global data lives in sim_io.c; the link-layer-only test gets it from here
add_cfe_coverage_stubs("sim_io_globals"
  stubs/sim_io_global_stubs.c
)
target_link_libraries(coverage-sim_io_globals-stubs ut_core_api_stubs ut_assert)
target_include_directories(coverage-sim_io_globals-stubs PUBLIC ../fsw/inc)
target_include_directories(coverage-sim_io_globals-stubs PUBLIC ../fsw/src)

set(SIM_IO_SRC_DIR "${PROJECT_SOURCE_DIR}/fsw/src")

add_cfe_coverage_test(sim_io sim_io_link
  "${PROJECT_SOURCE_DIR}/unit-test/sim_io_link_tests.c"
  "${SIM_IO_SRC_DIR}/sim_io_link.c"
)
add_cfe_coverage_dependency(sim_io sim_io_link sim_io_internal sim_io_globals)

add_cfe_coverage_test(sim_io sim_io
  "${PROJECT_SOURCE_DIR}/unit-test/sim_io_tests.c"
  "${SIM_IO_SRC_DIR}/sim_io.c"
  "${SIM_IO_SRC_DIR}/sim_io_link.c"
)
add_cfe_coverage_dependency(sim_io sim_io sim_io_internal)
