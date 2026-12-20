// Cases for MPU_REGION(), one per -D<case>, see CMakeLists.txt
#include "mpu_region.h"

typedef struct { void *pvBaseAddress; uint32_t ulLengthInBytes; uint32_t ulParameters; } MemoryRegion_t;
#define READ_ONLY 6

#if defined GOOD_REGION
uint8_t __attribute__((aligned(256))) buffer[256];
#elif defined GOOD_STRUCT_REGION
typedef struct { char string[1020]; int length; } string_buffer_t;
string_buffer_t __attribute__((aligned(sizeof(string_buffer_t)))) buffer;
#elif defined SMALLER_THAN_REGION
// larus-breeze/sw_sensor#334: 172 bytes in a 256 byte region
uint8_t __attribute__((aligned(256))) buffer[172];
#elif defined TOO_SMALL
uint8_t __attribute__((aligned(16))) buffer[16];
#elif defined NOT_ALIGNED
uint8_t __attribute__((aligned(128))) buffer[256];
#endif

// as in TaskParameters_t: a constant initializer
const MemoryRegion_t regions[] = { MPU_REGION( buffer, READ_ONLY), { 0, 0, 0 } };

static_assert (sizeof (regions) == 2 * sizeof (MemoryRegion_t), "");
