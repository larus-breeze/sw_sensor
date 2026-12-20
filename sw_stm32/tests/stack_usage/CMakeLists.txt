# Host test: scripts/check_stack_usage.py, the stack check of the CI build
# (#331). Feeds it call graphs in the format of gcc -fcallgraph-info=su.
#
#   cmake -S sw_stm32/tests/stack_usage -B build/stack_usage_test
#   ctest --test-dir build/stack_usage_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(stack_usage_test NONE)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
get_filename_component(SW_STM32 "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

enable_testing()
add_test(NAME check_stack_usage
  COMMAND ${Python3_EXECUTABLE} -m unittest -v test_check_stack_usage
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
set_tests_properties(check_stack_usage PROPERTIES
  ENVIRONMENT "SW_STM32_SCRIPTS=${SW_STM32}/scripts;PYTHONDONTWRITEBYTECODE=1")
