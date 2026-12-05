/** *****************************************************************************
 * @file    	CAN_bridge.h
 * @brief   	CAN bus access for WLAN clients via the ESP32 SPI2 link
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

#ifndef COMMUNICATION_CAN_BRIDGE_H_
#define COMMUNICATION_CAN_BRIDGE_H_

#include "generic_CAN_driver.h"
#include "wlan_link_protocol.h"

// See documentation/wlan_link.md, section "CAN bridge".

extern volatile bool can_bridge_active;

void can_bridge_capture (const CANpacket &p, uint8_t flags);

//!< called for every frame received from the bus and every frame CAN_send()
//!< put on it - only a flag check while no WLAN client uses the bridge
static inline void can_bridge_tap (const CANpacket &p, uint8_t flags)
{
  if (can_bridge_active)
    can_bridge_capture (p, flags);
}

//!< Handles one CAN_EXCHANGE request (without its CRC32 trailer): sends its
//!< frames, then writes the response payload (wlan_link_can_exchange_response_t
//!< + captured frames) to 'response'. Returns the response length, or 0 if
//!< the request is malformed.
uint32_t can_bridge_exchange (const uint8_t *request, uint32_t request_len,
			      uint8_t *response, uint32_t response_capacity);

//!< Deactivates the bridge once the ESP32 has stopped polling. Returns true
//!< if it was deactivated by this call.
bool can_bridge_check_idle (void);

#endif /* COMMUNICATION_CAN_BRIDGE_H_ */
