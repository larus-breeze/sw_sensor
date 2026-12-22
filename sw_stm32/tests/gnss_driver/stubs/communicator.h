// Host test build: the parts of Communication/communicator.h that the GNSS
// driver and GNSS.cpp use (the real header pulls in the whole AHRS).
#ifndef COMMUNICATOR_H_
#define COMMUNICATOR_H_
#include <stdint.h>
#include "FreeRTOS_wrapper.h"
#include "GNSS.h"
#include "reminder_flag.h"

extern D_GNSS_coordinates_t coordinates;
extern reminder_flag GNSS_new_data_ready;
extern Mutex GNSS_data_guard;

void test_set_TOW (int32_t time_TOW_now); // records the clock offset (gnss_driver_test.cpp)
inline void set_TOW (int32_t time_TOW_now) { test_set_TOW (time_TOW_now); }
#endif
