/** *****************************************************************************
 * @file    	CAN_distributor.cpp
 * @brief   	implements a Publisher/Subscriber pattern for CAN packets
 * @author  	Dr. Klaus Schaefer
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
#include "candriver.h"
#include "CAN_distributor.h"
#include "CAN_bridge.h"
#include "signal_flight_event.h"

#define CAN_LIST_SIZE 10

COMMON CAN_distributor_entry CAN_distributor_list[CAN_LIST_SIZE];

bool subscribe_CAN_messages( const CAN_distributor_entry &that)
{
  for( unsigned i=0; i<CAN_LIST_SIZE; ++i)
    {
      if( CAN_distributor_list[i].queue == 0) // queue == 0 means: entry = empty
	{
	  CAN_distributor_list[i]=that;
	  return true;
	}
    }
  return false; // list already full
}

//! packets currently being dropped in a row (0 = all subscribers keep up)
static unsigned CAN_drop_streak = 0;

//! A subscriber queue may be full, e.g. CAN_RX during boot while the uSD task
//! holds the CPU for flash work. Losing a CAN packet must not reset the sensor
//! (this was an ASSERT): drop it and report the streak once as
//! CAN_QUEUE_OVERFLOW, value 0 at its start and the number of lost packets
//! (capped at 0x7fff) at its end, i.e. at the next packet delivered.
static inline void distribute_CAN_packet(const CANpacket &p)
{
  bool delivered = false;
  bool dropped = false;

  for(unsigned i=0; i<CAN_LIST_SIZE; ++i)
    {
      if( CAN_distributor_list[i].queue ==0) // end of list
	break;
      if( (p.id & CAN_distributor_list[i].ID_mask) == CAN_distributor_list[i].ID_value)
	{
	  if( CAN_distributor_list[i].queue->send( p, NO_WAIT))
	    delivered = true;
	  else
	    dropped = true;
	}
    }

  if( dropped)
    {
      if( CAN_drop_streak == 0)
	signal_debug_event( CAN_QUEUE_OVERFLOW, 0);
      if( CAN_drop_streak < 0x7fff)
	++CAN_drop_streak;
    }
  else if( delivered && (CAN_drop_streak > 0))
    {
      signal_debug_event( CAN_QUEUE_OVERFLOW, (int16_t)CAN_drop_streak);
      CAN_drop_streak = 0;
    }
}

#define CAN_LINK_POLL_MS	100	//!< link-state check interval
#define CAN_LINK_UP_MS		1000	//!< error-free time to report CAN_BUS_OK

//! Logs CAN link changes: CAN_BUS_ERROR when the driver goes off after a bus
//! error, CAN_BUS_OK when it has been back on for 1 s without error. The
//! sensor transmits all the time, so with no other node on the bus (cable
//! off) the missing ACK raises an error within ms of each 10 s restart: an
//! error-free second means frames get through. Repeated errors while the
//! link is down are not logged again.
static void check_CAN_link( void)
{
  static bool link_up = false;
  static bool ever_up = false;
  static TickType_t down_since = 0;	//!< tick of the CAN_BUS_ERROR
  static TickType_t error_free_since = 0;	//!< tick of the last error or restart

  TickType_t now = xTaskGetTickCount();
  uint32_t esr;

  if( CAN_driver.fetch_bus_error( esr))
    {
      if( link_up)
	{
	  uint16_t value = (uint16_t)( (esr & (CAN_ESR_EWGF | CAN_ESR_EPVF | CAN_ESR_BOFF | CAN_ESR_LEC))
				      | (((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos) << 8));
	  signal_debug_event( CAN_BUS_ERROR, (int16_t)value);
	  link_up = false;
	  down_since = now;
	}
      error_free_since = now;
      return;
    }

  if( ! CAN_driver.ready()) // waiting for the 10 s restart
    {
      error_free_since = now;
      return;
    }

  if( ! link_up && (now - error_free_since >= CAN_LINK_UP_MS))
    {
      unsigned seconds = 0; // first time after power-up
      if( ever_up)
	{
	  seconds = (now - down_since) / 1000;
	  if( seconds > 0x7fff)
	    seconds = 0x7fff;
	}
      signal_debug_event( CAN_BUS_OK, (int16_t)seconds);
      link_up = ever_up = true;
    }
}

void CAN_RX_task_code (void*)
{
  CANpacket p;
  while (1)
    {
      if( CAN_driver.receive( p, CAN_LINK_POLL_MS))
	{
	  can_bridge_tap( p, 0);
	  distribute_CAN_packet(p);
	}
      check_CAN_link();
    }
}

Task CAN_RX_task (CAN_RX_task_code, "CAN_DISTRB");


#if RUN_CAN_DISTRIBUTION_TEST

unsigned CAN_packet_counter;
Queue < CANpacket> packet_q(3,"DIST_TST_Q");

void CAN_distribution_test( void *)
{
  {
    CAN_distributor_entry my_entry{ 0xffff, 0x13+6, &packet_q};
    subscribe_CAN_messages( my_entry);
  }

  while( true)
    {
      CANpacket p;
      packet_q.receive(p);
      ++CAN_packet_counter;
    }
}

Task CAN_distribution_tester(
    CAN_distribution_test,
    "CAN_DIST",
    configMINIMAL_STACK_SIZE,
    0,
    STANDARD_TASK_PRIORITY + 1
    );

#endif


