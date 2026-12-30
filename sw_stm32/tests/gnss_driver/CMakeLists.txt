# Host test: runs the real GNSS_driver.cpp and GNSS.cpp against recorded
# receiver output, with HAL, DMA and FreeRTOS simulated (see sim.cpp).
#   cmake -S sw_stm32/tests/gnss_driver -B build/gnss_driver_test
#   cmake --build build/gnss_driver_test && ctest --test-dir build/gnss_driver_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(gnss_driver_test CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(SW_STM32 ${CMAKE_CURRENT_SOURCE_DIR}/../..)
# another driver version can be tested by pointing this to its source
# (it must set GNSS_reception_time_us, see GNSS.cpp)
set(GNSS_DRIVER_SOURCE ${SW_STM32}/Communication/GNSS_driver.cpp CACHE FILEPATH "GNSS driver under test")

add_executable(gnss_driver_test
  gnss_driver_test.cpp
  sim.cpp
  ${GNSS_DRIVER_SOURCE}
  ${SW_STM32}/Drivers/Custom/GNSS.cpp)
# message parser, if the driver uses one
if(EXISTS ${SW_STM32}/Drivers/Custom/UBX_receiver.cpp)
  target_sources(gnss_driver_test PRIVATE ${SW_STM32}/Drivers/Custom/UBX_receiver.cpp)
endif()

# the stubs come first, so they replace the firmware's own headers
target_include_directories(gnss_driver_test PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/stubs
  ${SW_STM32}/Communication
  ${SW_STM32}/Drivers/Custom
  ${SW_STM32}/lib/NAV_Algorithms
  ${SW_STM32}/lib/Generic_Algorithms
  ${SW_STM32}/lib/Output_Formatter
  ${SW_STM32}/lib/Persistent_Data)

target_compile_options(gnss_driver_test PRIVATE -Wall -Wno-unused-but-set-variable)

enable_testing()
# The recording has a poor sky view: float or no carrier solution throughout, so
# the epoch pairing tests pretend the carrier-phase ambiguities were fixed.
add_test(NAME gnss_driver_x20d
  COMMAND gnss_driver_test ${CMAKE_CURRENT_SOURCE_DIR}/data/x20d_hdg200_pvt-daheading_60s.bin
          --force-carrier-fixed)
# The same recording with every NAV-DAHEADING 25 ms after its NAV-PVT (on the
# sensor it follows within about 1 ms). The driver starts each reception after
# 5 ms of silence, so it pairs such a NAV-DAHEADING with the next NAV-PVT: the
# heading is then dropped, but neither the NAV-PVT nor a heading of another
# epoch may get through.
add_test(NAME gnss_driver_x20d_late_heading
  COMMAND gnss_driver_test ${CMAKE_CURRENT_SOURCE_DIR}/data/x20d_hdg200_pvt-daheading_60s.bin
          --force-carrier-fixed --heading-delay-ms 25 --min-heading-percent 0)
# Heading plausibility (GNSS.cpp): as recorded, without a configured baseline,
# no heading may get through (the receiver flags them valid nevertheless) ...
add_test(NAME gnss_driver_x20d_float_heading_rejected
  COMMAND gnss_driver_test ${CMAKE_CURRENT_SOURCE_DIR}/data/x20d_hdg200_pvt-daheading_60s.bin)
# ... with a configured baseline exactly those within 100 mm of it
# (the recorded lengths scatter from 2.8 to 5.9 m, 143 epochs within 5.65 m +- 0.1 m)
add_test(NAME gnss_driver_x20d_float_heading_baseline
  COMMAND gnss_driver_test ${CMAKE_CURRENT_SOURCE_DIR}/data/x20d_hdg200_pvt-daheading_60s.bin
          --baseline-mm 5650)
# Other tasks delay the GNSS task by up to 3 ms: this must not reach the clock.
add_test(NAME gnss_driver_x20d_task_latency
  COMMAND gnss_driver_test ${CMAKE_CURRENT_SOURCE_DIR}/data/x20d_hdg200_pvt-daheading_60s.bin
          --force-carrier-fixed --task-latency-us 3000)
