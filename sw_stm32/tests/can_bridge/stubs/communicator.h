// Host stub: flight state set by the test.
#pragma once
extern bool host_airborne;
static inline bool is_airborne (void) { return host_airborne; }
