# Host test: CAN bridge (Communication/CAN_bridge.cpp) - capture, sending in
# order, rate limit and session timeout.
#
#   cmake -S sw_stm32/tests/can_bridge -B build/can_bridge_test
#   cmake --build build/can_bridge_test
#   ctest --test-dir build/can_bridge_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(can_bridge_test CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_EXTENSIONS ON) # gnu++14, as in the firmware build

get_filename_component(SW_STM32 "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

# Copies, so that their includes find the stubs first and not the real
# headers next to the originals.
configure_file("${SW_STM32}/Communication/CAN_bridge.cpp" "${CMAKE_CURRENT_BINARY_DIR}/CAN_bridge_host.cpp" COPYONLY)
foreach(header CAN_bridge.h wlan_link_protocol.h)
  configure_file("${SW_STM32}/Communication/${header}" "${CMAKE_CURRENT_BINARY_DIR}/include/${header}" COPYONLY)
endforeach()

add_executable(can_bridge_test
  can_bridge_test.cpp
  "${CMAKE_CURRENT_BINARY_DIR}/CAN_bridge_host.cpp")

target_include_directories(can_bridge_test PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/stubs"
  "${CMAKE_CURRENT_BINARY_DIR}/include"
  "${SW_STM32}/lib/Output_Formatter") # generic_CAN_driver.h
target_compile_options(can_bridge_test PRIVATE -Wall)

enable_testing()
foreach(scenario capture send_in_order rate_limit locked bus_busy malformed overflow idle_timeout)
  add_test(NAME ${scenario} COMMAND can_bridge_test ${scenario})
endforeach()
