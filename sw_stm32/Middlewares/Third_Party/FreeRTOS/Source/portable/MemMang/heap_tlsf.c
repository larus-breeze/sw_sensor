#define MPU_WRAPPERS_INCLUDED_FROM_API_FILE

#include "FreeRTOS.h"
#include "task.h"
#include "FreeRTOSConfig.h"

//#define TLSF_DUMP 1
#if TLSF_DUMP
#include "semihosting.h"
#include "Trace.h"
#endif

#undef MPU_WRAPPERS_INCLUDED_FROM_API_FILE

#include "tlsf.h"

tlsf_t * __attribute__ ((section ("user_data"))) the_tlsf;

/* heap statistics for vPortGetHeapStats() */
static size_t __attribute__ ((section ("user_data"))) min_ever_free_bytes;
static size_t __attribute__ ((section ("user_data"))) successful_allocations;
static size_t __attribute__ ((section ("user_data"))) successful_frees;

static void heap_stats_walker( void* ptr, size_t size, int used, void* user)
{
  (void)ptr;
  HeapStats_t * stats = (HeapStats_t *)user;
  if( used)
    return;
  stats->xAvailableHeapSpaceInBytes += size;
  ++stats->xNumberOfFreeBlocks;
  if( size > stats->xSizeOfLargestFreeBlockInBytes)
    stats->xSizeOfLargestFreeBlockInBytes = size;
  if( size < stats->xSizeOfSmallestFreeBlockInBytes)
    stats->xSizeOfSmallestFreeBlockInBytes = size;
}

/* walk the pool, scheduler must be suspended */
static void walk_heap( HeapStats_t * stats)
{
  stats->xAvailableHeapSpaceInBytes = 0;
  stats->xSizeOfLargestFreeBlockInBytes = 0;
  stats->xSizeOfSmallestFreeBlockInBytes = (size_t)-1;
  stats->xNumberOfFreeBlocks = 0;
  tlsf_walk_pool( tlsf_get_pool( the_tlsf), heap_stats_walker, stats);
  if( stats->xNumberOfFreeBlocks == 0)
    stats->xSizeOfSmallestFreeBlockInBytes = 0;
}

/* allocations are rare (task and queue creation), so an exact walk is affordable */
static void update_min_ever_free( void)
{
  HeapStats_t stats;
  walk_heap( &stats);
  if( stats.xAvailableHeapSpaceInBytes < min_ever_free_bytes)
    min_ever_free_bytes = stats.xAvailableHeapSpaceInBytes;
}

void vPortInitMemory(void)
{
  the_tlsf = tlsf_create_with_pool( &__FreeRTOS_heap_begin__, &__FreeRTOS_heap_end__ - &__FreeRTOS_heap_begin__);
  min_ever_free_bytes = (size_t)-1;
  successful_allocations = 0;
  successful_frees = 0;
  update_min_ever_free();
#if DUMP
  trace_printf ("Memory Pool: 0x%08X-0x%08X\n", &__FreeRTOS_heap_begin__, &__FreeRTOS_heap_end__);
#endif
}

void vPortGetHeapStats( HeapStats_t * pxHeapStats)
{
  vTaskSuspendAll();
  walk_heap( pxHeapStats);
  pxHeapStats->xMinimumEverFreeBytesRemaining = min_ever_free_bytes;
  pxHeapStats->xNumberOfSuccessfulAllocations = successful_allocations;
  pxHeapStats->xNumberOfSuccessfulFrees = successful_frees;
  xTaskResumeAll();
}

size_t xPortGetFreeHeapSize( void)
{
  HeapStats_t stats;
  vTaskSuspendAll();
  walk_heap( &stats);
  xTaskResumeAll();
  return stats.xAvailableHeapSpaceInBytes;
}

size_t xPortGetMinimumEverFreeHeapSize( void)
{
  return min_ever_free_bytes;
}

void * pvPortMalloc(size_t xWantedSize)
{
   vTaskSuspendAll();
   void * res = tlsf_malloc( the_tlsf, xWantedSize);
   if( res)
     {
       ++successful_allocations;
       update_min_ever_free();
     }
   xTaskResumeAll();
#if DUMP
   trace_printf ("Alloc: 0x%08X-0x%08X\n", res, res + xWantedSize -1);
#endif
   return res;
}

void * pvPortMallocAlignedMemory(size_t xWantedSize, size_t alignment)
{
   vTaskSuspendAll();
   void * res = tlsf_memalign( the_tlsf, alignment, xWantedSize);
   if( res)
     {
       ++successful_allocations;
       update_min_ever_free();
     }
   xTaskResumeAll();
#if DUMP
   trace_printf ("Alloc: 0x%08X-0x%08X aligned 0x%08X\n", res, res + xWantedSize -1, alignment);
#endif
   return res;
}

void vPortFree(void *pv)
{
   vTaskSuspendAll();
   if( pv)
     {
       tlsf_free( the_tlsf, pv);
       ++successful_frees;
     }
   xTaskResumeAll();
}

void * pvPortRealloc(void *pv, size_t xWantedSize)
{
   vTaskSuspendAll();
   void * res = tlsf_realloc(the_tlsf, pv, xWantedSize);
   if( res)
     update_min_ever_free();
   xTaskResumeAll();
   return res;
}
