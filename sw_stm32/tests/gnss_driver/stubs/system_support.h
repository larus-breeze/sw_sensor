// Host test build: the firmware's time functions run on the simulated time.
#ifndef INC_SYSTEM_SUPPORT_H_
#define INC_SYSTEM_SUPPORT_H_
#include "sim.h"
inline uint64_t getTime_usec (void) { return sim_now_us (); }
inline uint64_t getTime_usec_from_ISR (void) { return sim_now_us (); }
#endif
