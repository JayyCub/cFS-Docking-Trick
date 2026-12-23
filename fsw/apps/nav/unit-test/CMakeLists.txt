# SPDX-License-Identifier: Apache-2.0
##################################################################
#
# Unit test build recipe for NAV (NASA UT-Assert coverage tests).
# Invoked from the parent directory when unit tests are enabled.
#
# One coverage test executable per source file:
#   coverage-nav-nav_filter   nav_filter_tests.c  (real estimator, no stubs)
#   coverage-nav-nav          nav_app_tests.c     (app shell, estimator stubbed)
#
##################################################################

# Fixtures and the sensor generator: the flight table and truth-based SIM_STATE frames
add_cfe_coverage_stubs("nav_fixture"
  utilities/nav_test_fixture.c
)

# App test harness (event/message capture, scripted pipe) and stubs of nav_filter.c
add_cfe_coverage_stubs("nav_internal"
  utilities/nav_app_test_utils.c
  stubs/nav_filter_stubs.c
)

foreach(LIB nav_fixture nav_internal)
  target_link_libraries(coverage-${LIB}-stubs ut_core_api_stubs ut_assert m)
  target_include_directories(coverage-${LIB}-stubs PUBLIC
    $<TARGET_PROPERTY:nav,INCLUDE_DIRECTORIES>
    ${CMAKE_CURRENT_SOURCE_DIR}/utilities
  )
endforeach()
target_link_libraries(coverage-nav_internal-stubs coverage-nav_fixture-stubs)

# nav_filter.c: the estimation core, with the fixtures only
add_cfe_coverage_test(nav nav_filter
  "${CMAKE_CURRENT_SOURCE_DIR}/nav_filter_tests.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/../fsw/src/nav_filter.c")
add_cfe_coverage_dependency(nav nav_filter nav_fixture)
target_include_directories(coverage-nav-nav_filter-testrunner PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/utilities)
target_link_libraries(coverage-nav-nav_filter-testrunner m)

# nav.c: the app shell, with nav_filter.c stubbed
add_cfe_coverage_test(nav nav
  "${CMAKE_CURRENT_SOURCE_DIR}/nav_app_tests.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/../fsw/src/nav.c")
add_cfe_coverage_dependency(nav nav nav_internal)
target_include_directories(coverage-nav-nav-testrunner PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/utilities)
target_link_libraries(coverage-nav-nav-testrunner m)
