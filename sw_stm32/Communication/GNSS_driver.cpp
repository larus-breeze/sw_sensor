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

#if RUN_GNSS

#define HALF_DATA_PACKET_TIMEOUT_MS 25
#define NEXT_PACKET_DELAY 250

COMMON UART_HandleTypeDef huart3;
COMMON DMA_HandleTypeDef hdma_usart3_rx;
COMMON  static TaskHandle_t USART3_task_Id = NULL;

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
    huart3.Init.BaudRate = 115200;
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
      // wait for transfer complete interrupt
      notify_result = xTaskNotifyWait(0xffffffff, 0xffffffff,
				      &pulNotificationValue,
				      HALF_DATA_PACKET_TIMEOUT_MS);
      if (notify_result != pdTRUE)
	{
	  HAL_UART_Abort (&huart3);
	  if( ! gnss_link_lost)
	    {
	      gnss_link_lost = true;
	      signal_debug_event( GNSS_TIMEOUT_FULL, notify_result & 0xffff);
	    }
	  continue;
	}

      HAL_UART_Abort (&huart3);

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
#if 1
      if ( result >= GNSS_ERROR_1)
	{
	  signal_debug_event( (debug_points)GNSS_DATA_ERROR, result & 0xffff);
	}
#endif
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
