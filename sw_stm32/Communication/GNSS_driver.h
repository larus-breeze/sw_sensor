/**
 @file usart3_driver.h
 @brief GNSS USART driver
 @author: Dr. Klaus Schaefer
 */

#define GPS_DMA_buffer_SIZE (sizeof( uBlox_pvt) + 8) // plus "u B class id size1 size2 ... cks1 cks2"
#define GPS_RELPOS_DMA_buffer_SIZE (sizeof( uBlox_relpos_NED) + 8) // plus "u B class id size1 size2 ... cks1 cks2"
#define GPS_DAHEADING_DMA_buffer_SIZE (sizeof( uBlox_DAHEADING) + 8) // plus "u B class id size1 size2 ... cks1 cks2"
#define USART_3_RX_BUFFER_SIZE (GPS_DMA_buffer_SIZE+GPS_RELPOS_DMA_buffer_SIZE)
#define USART_3_RX_BUFFER_SIZE_ROUND_UP 256

// Size and alignment of its MPU region, see mpu_region.h and communicator.cpp
extern uint8_t __ALIGNED(USART_3_RX_BUFFER_SIZE_ROUND_UP) USART_3_RX_buffer[USART_3_RX_BUFFER_SIZE_ROUND_UP];

void USART_3_runnable (void* using_DGNSS);
