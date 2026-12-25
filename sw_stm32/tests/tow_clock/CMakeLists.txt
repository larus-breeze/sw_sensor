# Host test: feedback control of the time-of-week clock (Communication/TOW_clock_control.h)
# with simulated GNSS epochs (arrival jitter, clock drift, outage, week rollover).
#   cmake -S sw_stm32/tests/tow_clock -B build/tow_clock_test
#   cmake --build build/tow_clock_test && ctest --test-dir build/tow_clock_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(tow_clock_test CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

get_filename_component(SW_STM32 "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

add_executable(tow_clock_test tow_clock_test.cpp)
target_include_directories(tow_clock_test PRIVATE "${SW_STM32}/Communication")
target_compile_options(tow_clock_test PRIVATE -Wall -Wextra)

enable_testing()
add_test(NAME tow_clock COMMAND tow_clock_test)
