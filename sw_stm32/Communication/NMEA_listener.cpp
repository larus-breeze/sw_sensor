/***********************************************************************//**
 * @file		NMEA_listener.cpp
 * @brief		NMEA listener for processing incoming NMEA Sentences
 * @author		Maximilian Betz
 * @copyright 		Copyright 2024. All rights reserved.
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
#include "FreeRTOS_wrapper.h"
#include "common.h"
#include "communicator.h"
#include "NMEA_format.h"
#include "usart_1_driver.h"
#include "ascii_support.h"
#include "generic_CAN_driver.h"
#include "CAN_output.h"

#define MAX_LEN 40

void NMEA_listener_task_runnable( void *)
{
  char rxNMEASentence[MAX_LEN];
  delay(5000); // allow data acquisition setup
  char rxByte;
  int i = 0;
  int len = 0;
  float value = 0.0f;
  char *ptr = NULL;
  CANpacket can_packet;
  gateway_event_logger gateway_log( NMEA_TO_CAN);

  can_packet.id = 0x522;  // static id as the sensor does not use dynamic addressing.
  can_packet.dlc = 8;

  while( true)
    {
      if(true == UART1_Receive((uint8_t*)&rxByte, portMAX_DELAY))
	{
	  if ('$' == rxByte)
	    {
	      i=0;
	    }
	  if (i < MAX_LEN -1)
	    {
	      rxNMEASentence[i] = rxByte;
	      i++;

	      if ('*' == rxByte)
		{
		  len = i + 2;  // Two checksum bytes after *
		}

	      if (i == len)
		{
		  // NMEA sentence is complete add string termination.
		  rxNMEASentence[i] = 0;

		  if(true == NMEA_checksum(rxNMEASentence))
		    {
//		      acquire_privileges(); // otherwise atof() will trigger an MPU fault !

		      rxNMEASentence[len-2] = 0; // Cut the checksum from the sentence for ASCII parsing

		      if (strncmp(rxNMEASentence,"$PLARS,H,MC,",12) == 0)
			{
			  ptr = &rxNMEASentence[12];
			  value = my_atof(ptr);
			  can_packet.data_h[0] = SYSWIDECONFIG_ITEM_ID_MC;
			  can_packet.data_h[1] = 0;
			  can_packet.data_f[1] = value;
			  CAN_enqueue(can_packet, portMAX_DELAY);
			  gateway_log.log( MC_CREADY, can_packet.data_f[1]);
			}
		      else if (strncmp(rxNMEASentence,"$PLARS,H,BAL,",13) == 0)
			{
			  ptr = &rxNMEASentence[13];
			  value = my_atof(ptr);
			  can_packet.data_h[0] = SYSWIDECONFIG_ITEM_ID_BALLAST_FRACTION;
			  can_packet.data_h[1] = 0;
			  can_packet.data_f[1] = value;
			  CAN_enqueue(can_packet, portMAX_DELAY);
			  gateway_log.log( BALLAST, can_packet.data_f[1]);
			}
		      else if (strncmp(rxNMEASentence,"$PLARS,H,BUGS,",14) == 0)
			{
			  ptr = &rxNMEASentence[14];
			  value = my_atof(ptr);
			  if(value < 0.0f)
			    {
			      value = 0;
			    }
			  if (value > 50.0f)
			    {
			      value = 50;
			    }
			  value = (value * 0.01f) + 1; //Scale to 1.0 ... 1.5
			  can_packet.data_h[0] = SYSWIDECONFIG_ITEM_ID_BUGS;
			  can_packet.data_h[1] = 0;
			  can_packet.data_f[1] = value;
			  CAN_enqueue(can_packet, portMAX_DELAY);
			  gateway_log.log( BUGS, can_packet.data_f[1]);
			}
		      else if (strncmp(rxNMEASentence,"$PLARS,H,QNH,",13) == 0)
			{
			  ptr = &rxNMEASentence[13];
			  value = my_atof(ptr);
			  can_packet.data_h[0] = SYSWIDECONFIG_ITEM_ID_QNH;
			  can_packet.data_h[1] = 0;
			  can_packet.data_f[1] = value * 100.0f; // NMEA hPa -> CAN Pa
			  CAN_enqueue(can_packet, portMAX_DELAY);
			  gateway_log.log( QNH, can_packet.data_f[1]);
			}
		      else if (strncmp(rxNMEASentence,"$PLARS,H,CIR,0",14) == 0)  //Circling 0 => STF mode
			{
			  can_packet.data_h[0] = SYSWIDECONFIG_ITEM_ID_VARIO_MODE;
			  can_packet.data_b[2] = 1;//1 is STF mode on can
			  CAN_enqueue(can_packet, portMAX_DELAY);
			  gateway_log.log( VARIO_MODE, (float32_t)can_packet.data_b[2]);
			}
		      else if (strncmp(rxNMEASentence,"$PLARS,H,CIR,1",14) == 0) // Circling 1 => Vario mode
			{
			  can_packet.data_h[0] = SYSWIDECONFIG_ITEM_ID_VARIO_MODE;
			  can_packet.data_b[2] = 0; //0 is vario mode on can
			  CAN_enqueue(can_packet, portMAX_DELAY);
			  gateway_log.log( VARIO_MODE, (float32_t)can_packet.data_b[2]);
			}
		      else if (strcmp(rxNMEASentence,"$g,s0*") == 0)  //Remote Control Vario mode
			{
			  can_packet.data_h[0] = SYSWIDECONFIG_ITEM_ID_VARIO_MODE;
			  can_packet.data_b[2] = 0; //vario/circling mode on can
			  CAN_enqueue(can_packet, portMAX_DELAY);
			  gateway_log.log( VARIO_MODE, (float32_t)can_packet.data_b[2]);
			}
		      else if (strcmp(rxNMEASentence,"$g,s1*") == 0) //Remote Control STF mode
			{
			  can_packet.data_h[0] = SYSWIDECONFIG_ITEM_ID_VARIO_MODE;
			  can_packet.data_b[2] = 1; //SpeedToFly/cruising mode on can
			  CAN_enqueue(can_packet, portMAX_DELAY);
			  gateway_log.log( VARIO_MODE, (float32_t)can_packet.data_b[2]);
			}
//		      drop_privileges();
		    }
		  i = 0;
		  len = 0;
		}
	    }
	  else
	    {
	      i = 0;
	      len = 0;
	    }
	}
      else
	{
	  i = 0;
	  len = 0;
	  vTaskDelay(100);
	}
    }
}

RestrictedTask NMEA_listener_task (NMEA_listener_task_runnable, "NMEA_IN", 256, 0, NMEA_LISTEN_PRIORITY);




