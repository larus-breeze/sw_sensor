# Host test: the scripts of the Renode start-up test (#334), without Renode:
# the EEPROM image of make_eeprom_image.py and the checks of
# renode_smoke_test.py. larus.repl is the platform the CI runs it on.
#
#   cmake -S sw_stm32/tests/renode -B build/renode_test
#   ctest --test-dir build/renode_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(renode_test NONE)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
get_filename_component(SW_STM32 "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

enable_testing()
add_test(NAME renode_scripts
  COMMAND ${Python3_EXECUTABLE} -m unittest -v test_renode_scripts
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
set_tests_properties(renode_scripts PROPERTIES
  ENVIRONMENT "SW_STM32_SCRIPTS=${SW_STM32}/scripts;PYTHONDONTWRITEBYTECODE=1")
