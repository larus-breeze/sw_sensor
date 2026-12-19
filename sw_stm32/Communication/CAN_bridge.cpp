/** *****************************************************************************
 * @file    	CAN_bridge.cpp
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

#include "system_configuration.h"
#include "FreeRTOS_wrapper.h"
#include "common.h"
#include "candriver.h"
#include "CAN_bridge.h"
#include <string.h>

// The ESP32 polls every few ms while a client is connected.
#define CAN_BRIDGE_IDLE_TIMEOUT_MS      2000u

// Token bucket for sent frames: the burst covers one sw_tools/can_sw_update
// block (75 frames), the rate is about a quarter of a 1 Mbit/s bus.
#define CAN_BRIDGE_SEND_BURST           128u
#define CAN_BRIDGE_SEND_RATE_PER_S     2000u

// A frame takes ~130 us at 1 Mbit/s. Longer means no other node ACKs or the
// bus is off - give up on the rest of the request then.
#define CAN_BRIDGE_TX_IDLE_TIMEOUT_MS    10u

COMMON volatile bool can_bridge_active = false;

// Allocated on first use, never freed: producers may still hold the handle
// after the bridge went inactive. Costs no heap unless the bridge is used.
COMMON static QueueHandle_t capture_queue = 0;
COMMON static uint32_t capture_dropped;
COMMON static TickType_t last_exchange_tick;
COMMON static uint32_t send_tokens;
COMMON static TickType_t send_tokens_tick;

void can_bridge_capture (const CANpacket &p, uint8_t flags)
{
  wlan_link_can_frame_t frame;
  frame.timestamp_ms = xTaskGetTickCount (); // 1 kHz tick
  frame.id = p.id;
  frame.dlc = (uint8_t) p.dlc;
  frame.flags = flags;
  frame.reserved[0] = frame.reserved[1] = 0;
  memcpy (frame.data, p.data_b, sizeof(frame.data));

  if (xQueueSendToBack (capture_queue, &frame, 0) != pdTRUE)
    __atomic_fetch_add (&capture_dropped, 1, __ATOMIC_RELAXED); // producers run in several tasks
}

static void refill_send_tokens (void)
{
  TickType_t now = xTaskGetTickCount ();
  uint32_t elapsed_ms = now - send_tokens_tick;
  if (elapsed_ms > 1000u)
    elapsed_ms = 1000u; // the bucket is full after 64 ms anyway, avoids an overflow below
  uint32_t refill = elapsed_ms * CAN_BRIDGE_SEND_RATE_PER_S / 1000u;
  if (refill == 0)
    return; // keep the fraction of a token for the next call
  send_tokens_tick = now;
  send_tokens += refill;
  if (send_tokens > CAN_BRIDGE_SEND_BURST)
    send_tokens = CAN_BRIDGE_SEND_BURST;
}

static bool wait_for_tx_mailboxes_empty (void)
{
  TickType_t start = xTaskGetTickCount ();
  while (! CAN_driver.tx_mailboxes_empty ())
    {
      TickType_t waited = xTaskGetTickCount () - start;
      if (waited >= pdMS_TO_TICKS (CAN_BRIDGE_TX_IDLE_TIMEOUT_MS))
	return false;
      if (waited >= 1)
	delay (1); // spin only within one tick: a whole request takes >10 ms, the
		   // lower-priority watchdog task may wait only ~9 ms (WWDG)
    }
  return true;
}

//!< sends one frame after the previous one has left its mailbox - keeps the
//!< order, see can_driver_t::tx_mailboxes_empty(). Not via CAN_send(), so
//!< the frame is not captured and echoed back to the WLAN client.
static uint8_t send_frame_in_order (const wlan_link_can_frame_t &frame)
{
  if ((frame.id > 0x7FFu) || (frame.dlc > 8u))
    return WLAN_LINK_CAN_STATUS_INVALID;
  if (send_tokens == 0)
    return WLAN_LINK_CAN_STATUS_RATE_LIMITED;
  if (! wait_for_tx_mailboxes_empty ())
    return WLAN_LINK_CAN_STATUS_BUS_BUSY;

  CANpacket p ((uint16_t) frame.id, frame.dlc);
  memcpy (p.data_b, frame.data, sizeof(p.data_b));
  // Until now CAN_task was the only sender, and send() is not reentrant:
  // it could preempt this task between picking a free mailbox and filling
  // it. Wait 0, nothing may block while the scheduler is suspended.
  vTaskSuspendAll ();
  bool sent = CAN_driver.ready () && CAN_driver.send (p, 0); // send() reports success while locked
  xTaskResumeAll ();
  if (! sent)
    return WLAN_LINK_CAN_STATUS_BUS_BUSY;

  --send_tokens;
  return 0;
}

static void activate (void)
{
  xQueueReset (capture_queue); // stale frames of an earlier session
  __atomic_store_n (&capture_dropped, 0, __ATOMIC_RELAXED);
  send_tokens = CAN_BRIDGE_SEND_BURST;
  send_tokens_tick = xTaskGetTickCount ();
  can_bridge_active = true;
}

uint32_t can_bridge_exchange (const uint8_t *request, uint32_t request_len,
			      uint8_t *response, uint32_t response_capacity)
{
  wlan_link_can_exchange_request_t request_header;
  if (request_len < sizeof(request_header))
    return 0;
  memcpy (&request_header, request, sizeof(request_header));
  if ((request_header.frame_count > WLAN_LINK_CAN_MAX_SEND)
      || (request_len != sizeof(request_header) + request_header.frame_count * sizeof(wlan_link_can_frame_t)))
    return 0;

  wlan_link_can_exchange_response_t response_header;
  memset (&response_header, 0, sizeof(response_header));

  if (capture_queue == 0)
    capture_queue = xQueueCreate (WLAN_LINK_CAN_MAX_CAPTURED, sizeof(wlan_link_can_frame_t));
  if (capture_queue == 0)
    {
      response_header.status = WLAN_LINK_CAN_STATUS_NO_MEMORY;
      response_header.rejected = request_header.frame_count;
      memcpy (response, &response_header, sizeof(response_header));
      return sizeof(response_header);
    }

  if (! can_bridge_active)
    activate ();
  last_exchange_tick = xTaskGetTickCount ();

  refill_send_tokens ();
  const uint8_t *next_frame = request + sizeof(request_header);
  for (unsigned i = 0; i < request_header.frame_count; ++i, next_frame += sizeof(wlan_link_can_frame_t))
    {
      // once one frame fails, send none of the following ones - a gap in a
      // frame sequence is worse than a shortened one
      if (response_header.status != 0)
	{
	  ++response_header.rejected;
	  continue;
	}
      wlan_link_can_frame_t frame;
      memcpy (&frame, next_frame, sizeof(frame));
      uint8_t status = send_frame_in_order (frame);
      response_header.status |= status;
      if (status == 0)
	++response_header.sent;
      else
	++response_header.rejected;
    }

  uint32_t max_frames = (response_capacity - sizeof(response_header)) / sizeof(wlan_link_can_frame_t);
  if (max_frames > WLAN_LINK_CAN_MAX_CAPTURED)
    max_frames = WLAN_LINK_CAN_MAX_CAPTURED;
  uint8_t *out = response + sizeof(response_header);
  wlan_link_can_frame_t frame;
  while ((response_header.frame_count < max_frames) && (xQueueReceive (capture_queue, &frame, 0) == pdTRUE))
    {
      memcpy (out, &frame, sizeof(frame));
      out += sizeof(frame);
      ++response_header.frame_count;
    }
  if (uxQueueMessagesWaiting (capture_queue) > 0)
    response_header.status |= WLAN_LINK_CAN_STATUS_MORE_PENDING;
  response_header.dropped = __atomic_load_n (&capture_dropped, __ATOMIC_RELAXED);

  memcpy (response, &response_header, sizeof(response_header));
  return sizeof(response_header) + response_header.frame_count * sizeof(wlan_link_can_frame_t);
}

bool can_bridge_check_idle (void)
{
  if (! can_bridge_active)
    return false;
  if ((xTaskGetTickCount () - last_exchange_tick) < pdMS_TO_TICKS (CAN_BRIDGE_IDLE_TIMEOUT_MS))
    return false;
  can_bridge_active = false;
  return true;
}
