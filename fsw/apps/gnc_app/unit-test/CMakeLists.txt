# SPDX-License-Identifier: Apache-2.0
##################################################################
#
# GNC_APP unit test build recipe (NASA UT-Assert coverage tests).
# Invoked from ../CMakeLists.txt when ENABLE_UNIT_TESTS is on.
#
# GNC_APP is one source file, so there is one test runner,
# coverage-gnc_app-gnc_app. Its test code is split over several files that
# each register their tests from one UtTest_Setup (gnc_app_tests.c); shared
# fixtures and message builders are in utilities/.
#
# The include directories (fsw/inc, fsw/src, the NAV, SIM_IO and RCS message
# headers, LC) and the libm link come from the gnc_app target, exactly as in
# the flight build (add_cfe_coverage_test copies them).
#
##################################################################

# gnc_app declares add_cfe_app_dependency(gnc_app lc) for the LC message
# headers. add_cfe_coverage_test turns every such dependency into a link
# against coverage-<dep>-stubs; LC only ships coverage-lc_internal-stubs and GNC
# calls no LC function, so an empty library satisfies the link.
if(NOT TARGET coverage-lc-stubs)
  add_library(coverage-lc-stubs INTERFACE)
endif()

add_cfe_coverage_test(gnc_app
  UNIT_NAME gnc_app
  TESTCASE_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/gnc_app_tests.c
    ${CMAKE_CURRENT_SOURCE_DIR}/gnc_app_init_tests.c
    ${CMAKE_CURRENT_SOURCE_DIR}/gnc_app_param_tests.c
    ${CMAKE_CURRENT_SOURCE_DIR}/gnc_app_phase_tests.c
    ${CMAKE_CURRENT_SOURCE_DIR}/gnc_app_control_tests.c
    ${CMAKE_CURRENT_SOURCE_DIR}/gnc_app_monitor_tests.c
    ${CMAKE_CURRENT_SOURCE_DIR}/gnc_app_command_tests.c
    ${CMAKE_CURRENT_SOURCE_DIR}/gnc_app_undock_tests.c
    ${CMAKE_CURRENT_SOURCE_DIR}/utilities/gnc_app_test_utils.c
  SUBJECT_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/../fsw/src/gnc_app.c
)

# Utilities and the flight parameter table source (included by the test utilities)
target_include_directories(coverage-gnc_app-gnc_app-testrunner PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/utilities
  ${CMAKE_CURRENT_SOURCE_DIR}/../fsw/tables)

# tanf()/sqrtf() are real libm calls, as in ../CMakeLists.txt
target_link_libraries(coverage-gnc_app-gnc_app-testrunner m)
