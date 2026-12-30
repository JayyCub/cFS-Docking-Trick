# SPDX-License-Identifier: Apache-2.0
##################################################################
#
# RCS unit test build recipe (NASA UT-Assert coverage tests).
# Invoked from the parent directory when unit tests are enabled.
#
# Tests are named coverage-rcs-<unit>:
#   rcs_alloc  rcs_alloc.c alone (NNLS allocation, PWM, table validation)
#   rcs_health rcs_health.c with the allocator (the weak-thruster monitor)
#   rcs        rcs.c with the real rcs_alloc.c and rcs_health.c: the app is driven through
#              RCS_Main, so ACT_REQ -> THRUSTER_CMD is checked end to end
#
##################################################################

add_cfe_coverage_stubs("rcs_internal"
  utilities/rcs_test_utils.c
)

target_link_libraries(coverage-rcs_internal-stubs ut_core_api_stubs ut_assert)

target_include_directories(coverage-rcs_internal-stubs PUBLIC utilities)
target_include_directories(coverage-rcs_internal-stubs PUBLIC ../fsw/inc)
target_include_directories(coverage-rcs_internal-stubs PUBLIC ../fsw/src)
target_include_directories(coverage-rcs_internal-stubs PUBLIC ${sim_io_MISSION_DIR}/fsw/inc)

# The global data lives in rcs.c; the allocator-only test gets it from here
add_cfe_coverage_stubs("rcs_globals"
  stubs/rcs_global_stubs.c
)
target_link_libraries(coverage-rcs_globals-stubs ut_core_api_stubs ut_assert)
target_include_directories(coverage-rcs_globals-stubs PUBLIC ../fsw/inc)
target_include_directories(coverage-rcs_globals-stubs PUBLIC ../fsw/src)
target_include_directories(coverage-rcs_globals-stubs PUBLIC ${sim_io_MISSION_DIR}/fsw/inc)

set(RCS_SRC_DIR "${PROJECT_SOURCE_DIR}/fsw/src")

add_cfe_coverage_test(rcs rcs_alloc
  "${PROJECT_SOURCE_DIR}/unit-test/rcs_alloc_tests.c"
  "${RCS_SRC_DIR}/rcs_alloc.c"
)
add_cfe_coverage_dependency(rcs rcs_alloc rcs_internal rcs_globals)
target_link_libraries(coverage-rcs-rcs_alloc-testrunner m)

add_cfe_coverage_test(rcs rcs_health
  "${PROJECT_SOURCE_DIR}/unit-test/rcs_health_tests.c"
  "${RCS_SRC_DIR}/rcs_health.c"
  "${RCS_SRC_DIR}/rcs_alloc.c"
)
add_cfe_coverage_dependency(rcs rcs_health rcs_internal rcs_globals)
target_link_libraries(coverage-rcs-rcs_health-testrunner m)

add_cfe_coverage_test(rcs rcs
  "${PROJECT_SOURCE_DIR}/unit-test/rcs_tests.c"
  "${RCS_SRC_DIR}/rcs.c"
  "${RCS_SRC_DIR}/rcs_health.c"
  "${RCS_SRC_DIR}/rcs_alloc.c"
)
add_cfe_coverage_dependency(rcs rcs rcs_internal)
target_link_libraries(coverage-rcs-rcs-testrunner m)
