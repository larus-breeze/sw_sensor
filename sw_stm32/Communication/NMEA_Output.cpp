/**
 * @file 	NMEA_Output.cpp
 * @brief 	Task for NMEA output to several serial interfaces
 * @author: 	Klaus Schaefer
 * @copyright 	Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * @license 	This project is released under the GNU Public License GPL-3.0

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
#include "FreeRTOS_wrapper.h"
#include "common.h"
#include "NMEA_format.h"
#include "CAN_listener.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usart_1_driver.h"
#include "usart_2_driver.h"
#include "bluetooth_HM19.h"
#include "communicator.h"
#include "system_state.h"
#include "sensor_dump.h"
#include "uSD_handler.h"
#include "git-commit-version.h"
#include "mpu_region.h"
#include "persistent_data.h"
#include "NMEA_Output.h"

COMMON string_buffer_t __ALIGNED( sizeof(string_buffer_t)) NMEA_buf;
COMMON bool NMEA_GGA_RMC_enabled; // COMMON is zeroed at start-up: set by NMEA_runnable()
extern USBD_HandleTypeDef hUsbDeviceFS; // from usb_device.c
extern Mutex GNSS_data_guard;

static void NMEA_runnable (void* data)
{
  bool success;
  suspend(); // and wait until the communicator wakes us up
  char fw_version[] = GIT_TAG_INFO;
  gateway_event_logger gateway_log( CAN_TO_NMEA);

  // this task stays privileged: it may read the EEPROM data
  NMEA_GGA_RMC_enabled = configuration( NMEA_GGA_RMC_OFF) < 0.5f;

  bool horizon_available = (system_state & HORIZON_NOT_AVAILABLE) == 0;

#if ACTIVATE_USB_NMEA
  MX_USB_DEVICE_Init();
  delay( 1);
#endif

re_initialize: // in case of USART hangup

#if ACTIVATE_USART_2_NMEA
  USART_2_Init ();
  delay( 1);
#endif
#if ACTIVATE_USART_1_NMEA
  USART_1_Init ();
  delay( 1);
#endif

  if( dump_sensor_readings)
  {
    MX_USB_DEVICE_Init(); // force using the USB ACM device
    unsigned i=0;
    for ( synchronous_timer t (10); true; t.sync ())
      {
        decimate_sensor_observations( observations, state_vector);
        ++i;
        if( i >= 50) // => 2 Hz output rate
  	{
  	  i=0;
  	  format_sensor_dump( observations, coordinates, state_vector, NMEA_buf);
  	  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, (uint8_t *)NMEA_buf.string, NMEA_buf.length);
  	  USBD_CDC_TransmitPacket(&hUsbDeviceFS);

#if ACTIVATE_USART_1_NMEA
  	success = USART_1_transmit_DMA( (uint8_t *)(NMEA_buf.string), NMEA_buf.length);
  	if( not success)
  	  goto re_initialize;
#endif
#if ACTIVATE_USART_2_NMEA
        USART_2_transmit_DMA( (uint8_t *)(NMEA_buf.string), NMEA_buf.length);
#endif
  	}
      }
  }

  unsigned decimating_counter = NMEA_DECIMATION_RATIO;
  for (synchronous_timer t (NMEA_REPORTING_PERIOD); true; t.sync ())
    {
      NMEA_buf.length = 0; // start at the beginning of the buffer

      horizon_available = (system_state & HORIZON_NOT_AVAILABLE) == 0;

      format_NMEA_string_fast( state_vector, NMEA_buf, horizon_available);
#if NMEA_DECIMATION_RATIO == 0
      GNSS_data_guard.lock();
	  format_NMEA_string_slow( observations, coordinates, state_vector, fw_version, NMEA_buf, NMEA_GGA_RMC_enabled);
      GNSS_data_guard.release();
#else
      if( --decimating_counter == 0)
	{
	  decimating_counter = NMEA_DECIMATION_RATIO;
	  bool ok = GNSS_data_guard.lock(100);
	  ASSERT( ok);
	  format_NMEA_string_slow( observations, coordinates, state_vector, fw_version, NMEA_buf, NMEA_GGA_RMC_enabled);
	  GNSS_data_guard.release();
	}
#endif
      //Check if there is a CAN Message received which needs to be replayed via a Larus NMEA PLARS Sentence.
      char *next = NMEA_buf.string + NMEA_buf.length;

      parameter_setting_message message;
      while( parameter_setting_queue.receive( message, NO_WAIT))
	{
	  format_PLARS( message.value, message.type, next);
	  gateway_log.log( message.type, message.value);
	}

      NMEA_buf.length = next - NMEA_buf.string;

#if ACTIVATE_USB_NMEA
      USBD_CDC_SetTxBuffer(&hUsbDeviceFS, (uint8_t *)NMEA_buf.string, NMEA_buf.length);
      USBD_CDC_TransmitPacket(&hUsbDeviceFS);
#endif
#if ACTIVATE_BLUETOOTH_HM19
      Bluetooth_Transmit( (uint8_t *)(NMEA_buf.string), NMEA_buf.length);
#endif
#if ACTIVATE_USART_1_NMEA
      success = USART_1_transmit_DMA( (uint8_t *)(NMEA_buf.string), NMEA_buf.length);
      if( not success)
	goto re_initialize;
#endif
#if ACTIVATE_USART_2_NMEA
      success = USART_2_transmit_DMA( (uint8_t *)(NMEA_buf.string), NMEA_buf.length);
      if( not success)
	goto re_initialize;
#endif
    }
}

static TaskParameters_t p =
  {
      NMEA_runnable,
      "NMEA",
      256, 0,
      (NMEA_USB_PRIORITY) | portPRIVILEGE_BIT,
      0,
      {
	{ COMMON_BLOCK, COMMON_SIZE, portMPU_REGION_READ_WRITE },
	MPU_REGION( NMEA_buf, portMPU_REGION_READ_WRITE),
	{ 0, 0, 0 }
      }
   };

COMMON RestrictedTask NMEA_task( p);

