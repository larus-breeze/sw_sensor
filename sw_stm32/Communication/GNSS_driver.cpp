/***********************************************************************//**
 * @file		GNSS_driver.cpp
 * @brief		GNSS data reception from a uBlox M9N or F9H satellite receiver
 * @author		Dr. Klaus Schaefer
 * @copyright 		Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * @license 		This project is released under the GNU Public License GPL-3.0

    <Larus Flight Sensor Firmware>

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.

 **************************************************************************/
#include "system_configuration.h"
#include "main.h"
#include "FreeRTOS_wrapper.h"
#include "stm32f4xx_hal.h"
#include "GNSS.h"
#include "GNSS_driver.h"
#include "signal_flight_event.h"
#include "system_support.h"

#if RUN_GNSS

#define HALF_DATA_PACKET_TIMEOUT_MS 25
#define GNSS_BAUDRATE 115200
#define UART_BITS_PER_BYTE 10 // start + 8 data + stop
#define NEXT_PACKET_DELAY 250

extern D_GNSS_coordinates_t coordinates; // communicator.cpp
extern Mutex GNSS_data_guard;            // communicator.cpp
extern uint64_t GNSS_reception_time_us;  // GNSS.cpp

COMMON UART_HandleTypeDef huart3;
COMMON DMA_HandleTypeDef hdma_usart3_rx;
COMMON  static TaskHandle_t USART3_task_Id = NULL;
COMMON static volatile uint64_t half_transfer_time_us; // set by the DMA interrupt, 0: none in this buffer

// configuration needed to suppress the superfluous messages on legacy F9P GNSS receivers
ROM uint8_t config_message_0[] = { 0xb5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x01, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x8b, 0xb5, 0x62, 0x06, 0x01, 0x02, 0x00, 0x01, 0x20, 0x2a, 0x53}; // timegps
ROM uint8_t config_message_1[] = { 0xb5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x0a, 0x0b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x40, 0xb5, 0x62, 0x06, 0x01, 0x02, 0x00, 0x0a, 0x0b, 0x1e, 0x50}; // hwmon2
ROM uint8_t config_message_2[] = { 0xb5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x0a, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x22, 0x32, 0xb5, 0x62, 0x06, 0x01, 0x02, 0x00, 0x0a, 0x09, 0x1c, 0x4e}; // hwmon

/**
 * @brief USART3 Initialization Function
 */
static inline void MX_USART3_UART_Init (void)
{
  GPIO_InitTypeDef GPIO_InitStruct = { 0 };
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /**USART3 GPIO Configuration
    PD8     ------> USART3_TX
    PD9     ------> USART3_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    hdma_usart3_rx.Instance = DMA1_Stream1;
    hdma_usart3_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart3_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart3_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart3_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart3_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart3_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart3_rx.Init.Mode = DMA_NORMAL;
    hdma_usart3_rx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_usart3_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart3_rx) != HAL_OK)
      ASSERT(0);

    __HAL_LINKDMA( &huart3, hdmarx, hdma_usart3_rx);

    huart3.Instance = USART3;
    huart3.Init.BaudRate = GNSS_BAUDRATE;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart3) != HAL_OK)
      ASSERT(0);

    HAL_NVIC_SetPriority (DMA1_Stream1_IRQn, STANDARD_ISR_PRIORITY, 0);
    HAL_NVIC_EnableIRQ (DMA1_Stream1_IRQn);

    HAL_NVIC_SetPriority (USART3_IRQn, STANDARD_ISR_PRIORITY, 0);
    HAL_NVIC_EnableIRQ (USART3_IRQn);
}

/**
 * @brief This function handles DMA2 stream2 global interrupt.
 */
extern "C" void
DMA1_Stream1_IRQHandler (void)
{
  BaseType_t HigherPriorityTaskWoken=0;
  // both flags: the interrupt is too late to tell the time of the half transfer
  if( __HAL_DMA_GET_FLAG( &hdma_usart3_rx, DMA_FLAG_HTIF1_5)
      && ! __HAL_DMA_GET_FLAG( &hdma_usart3_rx, DMA_FLAG_TCIF1_5))
    half_transfer_time_us = getTime_usec_from_ISR();
  HAL_DMA_IRQHandler (&hdma_usart3_rx);
  vTaskNotifyGiveFromISR( USART3_task_Id, &HigherPriorityTaskWoken);
  portEND_SWITCHING_ISR(HigherPriorityTaskWoken);
}

// The whole MPU region (USART_3_RX_BUFFER_SIZE_ROUND_UP, read-only also for
// privileged code, see communicator.cpp): no other object may share it, or
// writing that object while the region is active raises a MemManage fault
// (e.g. SystemTicks, written by SysTick while the USART3 task runs).
static_assert( USART_3_RX_BUFFER_SIZE <= USART_3_RX_BUFFER_SIZE_ROUND_UP, "USART3 RX buffer exceeds its MPU region");
uint8_t __ALIGNED(USART_3_RX_BUFFER_SIZE_ROUND_UP) USART_3_RX_buffer[USART_3_RX_BUFFER_SIZE_ROUND_UP];

#if MEASURE_GNSS_REFRESH_TIME
uint64_t getTime_usec(void);
COMMON uint64_t delta,start,gnss_max;
COMMON uint64_t gnss_min=-1;
#endif

#define QUIET_LINE_MS		5	// receiver silent this long: we are between two epochs
#define QUIET_LINE_TIMEOUT_MS	40	// give up waiting (busy line): start anyway, as before

//! The receiver sends one burst of UBX messages per epoch (X20D: ~17 ms of bytes at
//! 115200 baud every 100 ms) and the DMA reception has a fixed length. It must start in
//! the quiet gap between two bursts so that each buffer begins with the first message of
//! an epoch. Started inside a burst - after an epoch longer or shorter than expected, as
//! the receiver sends them without a fix - every following buffer started mid-message and
//! failed to decode, epoch after epoch. Polls the receiver while DMA and RX interrupt are
//! off (after HAL_UART_Abort): any received byte restarts the quiet time.
static void wait_for_quiet_line( void)
{
  unsigned quiet_ms = 0;
  for( unsigned t = 0; (quiet_ms < QUIET_LINE_MS) && (t < QUIET_LINE_TIMEOUT_MS); ++t)
    {
      bool activity = __HAL_UART_GET_FLAG( &huart3, UART_FLAG_RXNE)
		   || __HAL_UART_GET_FLAG( &huart3, UART_FLAG_ORE);
      (void) huart3.Instance->DR; // SR read above, then DR: clears RXNE, ORE and IDLE
      quiet_ms = activity ? 0 : quiet_ms + 1;
      delay( 1);
    }
}

//! end of the reception, calculated from the half-transfer interrupt: a byte count, not a task switch.
//! The burst has no gap longer than about 1 ms. 0 if there was no such interrupt.
static uint64_t reception_time_us( unsigned buffer_size)
{
  uint64_t half = half_transfer_time_us;
  if( half == 0)
    return 0;
  return half + ( ( buffer_size - buffer_size / 2) * UART_BITS_PER_BYTE * 1000000ull + GNSS_BAUDRATE / 2) / GNSS_BAUDRATE;
}

void USART_3_runnable (void *GNSS_type)
{
  GNSS_configuration_t gnss = *(GNSS_configuration_t *)GNSS_type;

  unsigned buffer_size = 0;

  switch( gnss)
  {
    case GNSS_TYPE_NOT_DEFINED:
      ASSERT( 0);
      break;
    case GNSS_M9N:
      buffer_size = GPS_DMA_buffer_SIZE;
      break;
    case GNSS_F9P_F9P:
      buffer_size = GPS_DMA_buffer_SIZE + GPS_RELPOS_DMA_buffer_SIZE;
      break;
    case GNSS_F9P_F9H:
      buffer_size = GPS_DMA_buffer_SIZE;
      break;
    case GNSS_X20D:
      buffer_size = GPS_DMA_buffer_SIZE + GPS_DAHEADING_DMA_buffer_SIZE;
      break;
  }

  MX_USART3_UART_Init ();
  drop_privileges();

  USART3_task_Id = xTaskGetCurrentTaskHandle ();

  volatile HAL_StatusTypeDef result;

  // Edge-triggered GNSS-link reporting: emit ONE debug event when the receiver
  // stops delivering buffers and ONE when it recovers, instead of flooding the
  // log (and adding scheduling jitter) with a timeout event every ~250 ms. Weak
  // indoor reception previously produced hundreds of GNSS_TIMEOUT events.
  bool gnss_link_lost = false;
  // Same for buffers that arrive but do not decode: report the first of a streak
  // (GNSS_DATA_ERROR + the leading bytes as GNSS_LOG) and GNSS_RECOVERED with the
  // streak length when decoding works again, not two events per epoch.
  unsigned bad_buffers = 0;

  if( gnss == GNSS_F9P_F9P)
    {
	HAL_UART_Transmit_IT (&huart3, (uint8_t *)config_message_0, sizeof(config_message_0));
	delay(10);
	HAL_UART_Transmit_IT (&huart3, (uint8_t *)config_message_1, sizeof(config_message_1));
	delay(10);
	HAL_UART_Transmit_IT (&huart3, (uint8_t *)config_message_2, sizeof(config_message_2));
	delay(10);
    }

  while (true)
    {

#if MEASURE_GNSS_REFRESH_TIME
      delta = getTime_usec() - start;
      if( delta >gnss_max)
	gnss_max=delta;
      if( delta < gnss_min)
	gnss_min=delta;
      start = getTime_usec();
#endif

      wait_for_quiet_line(); // start the fixed-length reception between two epochs
      half_transfer_time_us = 0; // DMA is off: no interrupt can interfere
      result = HAL_UART_Receive_DMA (&huart3, USART_3_RX_buffer, buffer_size);
      if (result != HAL_OK)
	{
	  HAL_UART_Abort (&huart3);
	  continue;
	}
      // wait for half transfer interrupt
      uint32_t pulNotificationValue;
      BaseType_t notify_result = xTaskNotifyWait(
	  0xffffffff, 0xffffffff, &pulNotificationValue, NEXT_PACKET_DELAY);

      if (notify_result != pdTRUE)
	{
	  HAL_UART_Abort (&huart3);
	  if( ! gnss_link_lost)
	    {
	      gnss_link_lost = true;
	      signal_debug_event( GNSS_TIMEOUT_HALF, notify_result & 0xffff);
	    }
	  continue;
	}
      ++GNSS_activity_counter; // half a buffer arrived: the receiver hardware responds

      // wait for transfer complete interrupt
      notify_result = xTaskNotifyWait(0xffffffff, 0xffffffff,
				      &pulNotificationValue,
				      HALF_DATA_PACKET_TIMEOUT_MS);
      if (notify_result != pdTRUE)
	{
	  // bytes received so far: read before the abort resets the DMA
	  unsigned received = buffer_size - __HAL_DMA_GET_COUNTER( huart3.hdmarx);
	  HAL_UART_Abort (&huart3);
	  if( ! gnss_link_lost)
	    {
	      gnss_link_lost = true;
	      signal_debug_event( GNSS_TIMEOUT_FULL, notify_result & 0xffff);
	    }
	  // Heading message missing: an X20D without a valid heading sends NAV-DAHEADING
	  // only once per second, an F9P rover without corrections no NAV-RELPOSNED (#351).
	  // Keep the complete NAV-PVT of the epoch instead of losing position and velocity.
	  if( ( ( gnss == GNSS_X20D) || ( gnss == GNSS_F9P_F9P))
	      && ( received >= GPS_DMA_buffer_SIZE))
	    {
	      // clear the heading first: no consumer may see this NAV-PVT with the old heading
	      GNSS_data_guard.lock();
	      coordinates.sat_fix_type &= ~SAT_HEADING;
	      GNSS_data_guard.release();

	      GNSS_reception_time_us = reception_time_us( buffer_size); // as if the buffer had been filled
	      GNSS_Result recovered = GNSS.update( USART_3_RX_buffer); // checks preamble and checksum
	      if( recovered < GNSS_ERROR_1)
		GNSS_new_data_ready.set();
	    }
	  continue;
	}

      HAL_UART_Abort (&huart3);

      GNSS_reception_time_us = reception_time_us( buffer_size);

      GNSS_Result result;

      switch( gnss)
      {
	default:
        case GNSS_TYPE_NOT_DEFINED:
          ASSERT( 0);
          break;
        case GNSS_M9N:
        case GNSS_F9P_F9H:
          result = GNSS.update (USART_3_RX_buffer);
          break;
        case GNSS_F9P_F9P:
        case GNSS_X20D:
          result = GNSS.update_combined (USART_3_RX_buffer, gnss);
          break;
      }
      if ( result >= GNSS_ERROR_1)
	{
	  if( bad_buffers == 0) // first bad buffer of a streak only
	    {
	      signal_debug_event( GNSS_DATA_ERROR, result & 0xffff);
	      // leading bytes: UBX class and id if aligned, payload bytes if not
	      signal_GNSS_log_event( (USART_3_RX_buffer[2] << 8) | USART_3_RX_buffer[3]);
	    }
	  if( bad_buffers < 0x7fff)
	    ++bad_buffers;
	}
      else if( bad_buffers > 0) // the buffers decode again
	{
	  signal_debug_event( GNSS_RECOVERED, (int16_t)bad_buffers); // value: bad buffers in the streak
	  bad_buffers = 0;
	}
      if( gnss_link_lost) // the receiver delivers buffers again
	{
	  gnss_link_lost = false;
	  signal_debug_event( GNSS_RECOVERED);
	}
      GNSS_new_data_ready.set();
    }
}

/**
 * @brief This function handles USART 2 global interrupt.
 */
extern "C" void USART3_IRQHandler (void)
{
  HAL_UART_IRQHandler (&huart3);
}


#endif
