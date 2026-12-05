/** *****************************************************************************
 * @file    can_bridge.h
 * @brief   CAN bus <-> WiFi TCP bridge (SLCAN / Lawicel ASCII protocol)
 *
 * Clients on CAN_BRIDGE_TCP_PORT see every frame received from the bus and
 * every frame the sensor sends, and can send frames. The STM32 is the
 * gateway, polled over the SPI link with CAN_EXCHANGE while a client is
 * connected. See documentation/wlan_link.md, "CAN bridge".
 *
 * @license This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef CAN_BRIDGE_H_
#define CAN_BRIDGE_H_

#include <Arduino.h>

#define CAN_BRIDGE_TCP_PORT  3333

void setupCanBridge (void); // call after setupWifi()
void handleCanBridge (void); // call from loop()

#endif /* CAN_BRIDGE_H_ */
