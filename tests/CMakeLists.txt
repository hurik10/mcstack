include(FetchContent)
FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.zip
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SYSTEM  # GoogleTest headers count as system headers: our strict warnings ignore them
)
FetchContent_MakeAvailable(googletest)

add_executable(mcstack_tests
  test_saturate.cpp
  units_test.cpp
  pid_test.cpp
  mass_damper_axis_test.cpp
)
target_link_libraries(mcstack_tests PRIVATE mcstack::core GTest::gtest_main)
mcstack_set_warnings(mcstack_tests)

# Registers each TEST() with ctest
include(GoogleTest)
gtest_discover_tests(mcstack_tests)
