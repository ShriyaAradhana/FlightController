cmake_minimum_required(VERSION 3.20)
project(flight_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)

#this is what moves to the ESP32 later.
add_library(fc_core
  src/fc/pid.cpp
  src/fc/mixer.cpp
  src/fc/angle_estimator.cpp
  src/fc/flight_controller.cpp
)
target_include_directories(fc_core PUBLIC include)
target_compile_options(fc_core PRIVATE -Wall -Wextra -Wpedantic)

# Desktop-only simulator: physics, sensor noise, harness.
add_library(sim_core
  src/sim/quad_model.cpp
  src/sim/harness.cpp
)
target_link_libraries(sim_core PUBLIC fc_core)
target_compile_options(sim_core PRIVATE -Wall -Wextra)

add_executable(flight_sim src/main.cpp)
target_link_libraries(flight_sim PRIVATE sim_core)

option(BUILD_TESTS "Build unit tests" ON)
if(BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.15.2
    GIT_SHALLOW TRUE)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  enable_testing()
  add_executable(fc_tests
    tests/test_pid.cpp
    tests/test_mixer.cpp
    tests/test_estimator.cpp
    tests/test_closed_loop.cpp
  )
  target_link_libraries(fc_tests PRIVATE sim_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(fc_tests)
endif()
