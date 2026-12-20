/**
 @file mpu_region.h
 @brief MPU region over exactly one object, checked at compile time
 */

#ifndef MPU_REGION_H_
#define MPU_REGION_H_

#include <stddef.h>
#include <stdint.h>

//! Region length for MPU_REGION(): fails to compile unless the object can be
//! one ARMv7-M MPU region on its own. An MPU region is a power of two of at
//! least 32 bytes, aligned to its size. If the object were smaller than its
//! region, the linker could put other objects into the rest of the region,
//! and they would get the region's access rights - for a read-only region a
//! MemManage fault on every write to them (larus-breeze/sw_sensor#334).
template <size_t size, size_t alignment>
constexpr uint32_t mpu_region_size (void)
{
  static_assert (size >= 32 && (size & (size - 1)) == 0,
		 "MPU region: the object's size must be a power of two of at least 32 bytes");
  static_assert (alignment >= size,
		 "MPU region: the object must be aligned to its size (__ALIGNED(sizeof object))");
  return size;
}

//! MemoryRegion_t entry { base, length, parameters } for TaskParameters_t that
//! covers exactly one object, e.g.
//!   MPU_REGION( NMEA_buf, portMPU_REGION_READ_WRITE)
//! The length is always sizeof(object), the checks are in mpu_region_size().
#define MPU_REGION( object, parameters) \
  { (void *) &(object), mpu_region_size< sizeof (object), __alignof__ (object)> (), (parameters) }

#endif /* MPU_REGION_H_ */
