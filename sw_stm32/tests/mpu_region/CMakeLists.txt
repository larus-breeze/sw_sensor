# Host test: the compile-time checks of MPU_REGION() in Core/Inc/mpu_region.h
# (#334). Each case is compiled on its own: the good ones must compile, the
# bad ones must fail with the matching static_assert message.
#
#   cmake -S sw_stm32/tests/mpu_region -B build/mpu_region_test
#   ctest --test-dir build/mpu_region_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(mpu_region_test CXX)

get_filename_component(SW_STM32 "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
enable_testing()

function(compile_case name expected)
  add_test(NAME ${name}
    COMMAND ${CMAKE_COMMAND}
      -DCXX=${CMAKE_CXX_COMPILER} -DINCLUDE=${SW_STM32}/Core/Inc
      -DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/mpu_region_cases.cpp
      -DCASE=${name} -DEXPECTED=${expected}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/compile_case.cmake)
endfunction()

compile_case(GOOD_REGION ok)
compile_case(GOOD_STRUCT_REGION ok)
compile_case(SMALLER_THAN_REGION "power of two")
compile_case(TOO_SMALL "power of two")
compile_case(NOT_ALIGNED "aligned to its size")
