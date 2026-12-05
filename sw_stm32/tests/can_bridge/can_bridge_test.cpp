// Host test for the CAN bridge (Communication/CAN_bridge.cpp).
//
// Runs can_bridge_exchange() as the WLAN link task would for CAN_EXCHANGE
// requests, with FreeRTOS queues and the CAN transmit mailboxes simulated.
// Time is simulated in microseconds; the tick count is in ms.
//
//   capture        received and sent frames come back in order, with flags
//                  and timestamps; nothing is captured while inactive
//   send_in_order  a 75-frame block (sw_tools/can_sw_update) goes out
//                  complete and in order while the mailboxes need time,
//                  yielding at least every 2 ms (watchdog task)
//   rate_limit     the token bucket allows a burst of 128, then 2 frames/ms
//   bus_busy       mailboxes that never empty: one timeout, rest rejected
//   locked         a driver locked after a bus error doesn't count as sent
//   malformed      requests whose length doesn't match are refused
//   overflow       a full capture buffer counts drops, MORE_PENDING
//                  is set when a response can't take all frames
//   idle_timeout   the bridge stops capturing 2 s after the last request
//                  and starts with an empty buffer again

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <deque>
#include <string>
#include <vector>

#include "FreeRTOS_wrapper.h"
#include "candriver.h"
#include "CAN_bridge.h"

// ---- simulated environment --------------------------------------------------

static uint64_t host_time_us;
int host_mailboxes_busy_polls;
int host_busy_polls_after_send;
int host_sent_while_pending;
bool host_scheduler_suspended;
int host_sent_while_scheduler_running;
bool host_driver_locked;
can_driver_t CAN_driver;

void host_advance_us (unsigned us) { host_time_us += us; }
TickType_t xTaskGetTickCount (void) { return (TickType_t) (host_time_us / 1000u); }
static uint64_t host_last_yield_us;
static uint64_t host_longest_busy_us; // without yielding to lower-priority tasks
void delay (TickType_t ticks)
{
  if (host_time_us - host_last_yield_us > host_longest_busy_us)
    host_longest_busy_us = host_time_us - host_last_yield_us;
  host_time_us += (uint64_t) ticks * 1000u;
  host_last_yield_us = host_time_us;
}
void vTaskSuspendAll (void) { host_scheduler_suspended = true; }
BaseType_t xTaskResumeAll (void) { host_scheduler_suspended = false; return pdFALSE; }

struct host_queue
{
  size_t length;
  size_t item_size;
  std::deque<std::vector<uint8_t>> items;
};

QueueHandle_t xQueueCreate (UBaseType_t length, UBaseType_t item_size)
{
  return new host_queue { length, item_size, {} };
}

BaseType_t xQueueSendToBack (QueueHandle_t queue, const void *item, TickType_t)
{
  if (queue->items.size () >= queue->length)
    return pdFALSE;
  const uint8_t *bytes = (const uint8_t *) item;
  queue->items.emplace_back (bytes, bytes + queue->item_size);
  return pdTRUE;
}

BaseType_t xQueueReceive (QueueHandle_t queue, void *item, TickType_t)
{
  if (queue->items.empty ())
    return pdFALSE;
  memcpy (item, queue->items.front ().data (), queue->item_size);
  queue->items.pop_front ();
  return pdTRUE;
}

BaseType_t xQueueReset (QueueHandle_t queue)
{
  queue->items.clear ();
  return pdTRUE;
}

UBaseType_t uxQueueMessagesWaiting (QueueHandle_t queue) { return queue->items.size (); }

// ---- helpers ------------------------------------------------------------------

static int failures;

#define CHECK(condition) \
  do { if (! (condition)) { printf ("FAILED %s:%d: %s\n", __FILE__, __LINE__, #condition); ++failures; } } while (0)

static wlan_link_can_frame_t make_frame (uint32_t id, uint8_t dlc, uint8_t first_byte)
{
  wlan_link_can_frame_t frame;
  memset (&frame, 0, sizeof(frame));
  frame.id = id;
  frame.dlc = dlc;
  for (unsigned i = 0; i < 8; ++i)
    frame.data[i] = (uint8_t) (first_byte + i);
  return frame;
}

static CANpacket make_packet (uint16_t id, uint8_t first_byte)
{
  CANpacket p (id, 8);
  for (unsigned i = 0; i < 8; ++i)
    p.data_b[i] = (uint8_t) (first_byte + i);
  return p;
}

struct exchange_result
{
  uint32_t length;
  wlan_link_can_exchange_response_t header;
  std::vector<wlan_link_can_frame_t> frames;
};

static exchange_result exchange (const std::vector<wlan_link_can_frame_t> &to_send,
				 uint32_t capacity = sizeof(wlan_link_can_exchange_response_t)
				     + WLAN_LINK_CAN_MAX_CAPTURED * sizeof(wlan_link_can_frame_t))
{
  wlan_link_can_exchange_request_t request_header = { (uint16_t) to_send.size (), { 0, 0 } };
  std::vector<uint8_t> request (sizeof(request_header) + to_send.size () * sizeof(wlan_link_can_frame_t));
  memcpy (request.data (), &request_header, sizeof(request_header));
  if (! to_send.empty ())
    memcpy (request.data () + sizeof(request_header), to_send.data (), to_send.size () * sizeof(wlan_link_can_frame_t));

  std::vector<uint8_t> response (capacity);
  exchange_result result;
  memset (&result.header, 0, sizeof(result.header));
  result.length = can_bridge_exchange (request.data (), (uint32_t) request.size (), response.data (), capacity);
  if (result.length == 0)
    return result;
  memcpy (&result.header, response.data (), sizeof(result.header));
  CHECK (result.length == sizeof(result.header) + result.header.frame_count * sizeof(wlan_link_can_frame_t));
  result.frames.resize (result.header.frame_count);
  if (result.header.frame_count > 0)
    memcpy (result.frames.data (), response.data () + sizeof(result.header),
	    result.header.frame_count * sizeof(wlan_link_can_frame_t));
  return result;
}

static std::vector<wlan_link_can_frame_t> block (unsigned count, uint32_t id)
{
  std::vector<wlan_link_can_frame_t> frames;
  for (unsigned i = 0; i < count; ++i)
    frames.push_back (make_frame (id, 8, (uint8_t) i));
  return frames;
}

// ---- scenarios ------------------------------------------------------------------

static void capture (void)
{
  can_bridge_tap (make_packet (0x100, 0), 0); // inactive: ignored

  exchange_result first = exchange ({});
  CHECK (first.length == sizeof(wlan_link_can_exchange_response_t));
  CHECK (first.header.frame_count == 0);
  CHECK (can_bridge_active);

  host_advance_us (3000);
  can_bridge_tap (make_packet (0x120, 0x10), 0);
  host_advance_us (5000);
  can_bridge_tap (make_packet (0x282, 0x20), WLAN_LINK_CAN_FLAG_TX);

  exchange_result second = exchange ({});
  CHECK (second.header.frame_count == 2);
  CHECK (second.header.status == 0);
  CHECK (second.header.dropped == 0);
  if (second.frames.size () == 2)
    {
      CHECK (second.frames[0].id == 0x120);
      CHECK (second.frames[0].flags == 0);
      CHECK (second.frames[0].dlc == 8);
      CHECK (second.frames[0].data[0] == 0x10 && second.frames[0].data[7] == 0x17);
      CHECK (second.frames[1].id == 0x282);
      CHECK (second.frames[1].flags == WLAN_LINK_CAN_FLAG_TX);
      CHECK (second.frames[1].timestamp_ms - second.frames[0].timestamp_ms == 5);
    }
}

static void send_in_order (void)
{
  exchange ({});
  std::vector<wlan_link_can_frame_t> frames = block (75, 0x7F3);
  frames[74].dlc = 3; // BlockDataLast is short

  host_busy_polls_after_send = 3; // ~150 us per frame on the bus
  host_last_yield_us = host_time_us;
  host_longest_busy_us = 0;
  exchange_result result = exchange (frames);
  size_t handed_over = CAN_driver.sent.size ();
  delay (0); // closes the last busy stretch

  CHECK (host_longest_busy_us <= 2000); // the watchdog task gets the CPU

  CHECK (result.header.sent == 75);
  CHECK (result.header.rejected == 0);
  CHECK (result.header.status == 0);
  CHECK (result.header.frame_count == 0); // frames sent by the bridge are not echoed
  CHECK (handed_over == 75);
  CHECK (host_sent_while_pending == 0); // bxCAN could reorder equal IDs otherwise
  CHECK (host_sent_while_scheduler_running == 0);
  CHECK (! host_scheduler_suspended);
  for (size_t i = 0; i < handed_over && i < frames.size (); ++i)
    {
      CHECK (CAN_driver.sent[i].id == 0x7F3);
      CHECK (CAN_driver.sent[i].data_b[0] == (uint8_t) i);
    }
  if (handed_over == 75)
    CHECK (CAN_driver.sent[74].dlc == 3);
}

static void rate_limit (void)
{
  exchange ({});
  exchange_result first = exchange (block (80, 0x7F3));
  CHECK (first.header.sent == 80);

  exchange_result second = exchange (block (80, 0x7F3));
  CHECK (second.header.sent == 48);
  CHECK (second.header.rejected == 32);
  CHECK (second.header.status == WLAN_LINK_CAN_STATUS_RATE_LIMITED);

  host_advance_us (16000); // 32 tokens
  exchange_result third = exchange (block (40, 0x7F3));
  CHECK (third.header.sent == 32);
  CHECK (third.header.rejected == 8);
  CHECK (CAN_driver.sent.size () == 160);
}

static void locked (void)
{
  exchange ({});
  host_driver_locked = true;
  exchange_result result = exchange (block (3, 0x7F3));
  CHECK (result.header.sent == 0);
  CHECK (result.header.rejected == 3);
  CHECK (result.header.status == WLAN_LINK_CAN_STATUS_BUS_BUSY);
}

static void bus_busy (void)
{
  exchange ({});
  host_mailboxes_busy_polls = -1;
  uint64_t start_us = host_time_us;
  exchange_result result = exchange (block (10, 0x7F3));
  uint64_t elapsed_us = host_time_us - start_us;

  CHECK (result.header.sent == 0);
  CHECK (result.header.rejected == 10);
  CHECK (result.header.status == WLAN_LINK_CAN_STATUS_BUS_BUSY);
  CHECK (CAN_driver.sent.empty ());
  CHECK (elapsed_us >= 10000 && elapsed_us < 20000); // one timeout, not ten
}

static void malformed (void)
{
  uint8_t response[64];
  uint8_t request[sizeof(wlan_link_can_exchange_request_t) + 2 * sizeof(wlan_link_can_frame_t)] = { 0 };

  request[0] = 3; // claims 3 frames, carries 2
  CHECK (can_bridge_exchange (request, sizeof(request), response, sizeof(response)) == 0);
  CHECK (can_bridge_exchange (request, 2, response, sizeof(response)) == 0);

  std::vector<uint8_t> too_many (sizeof(wlan_link_can_exchange_request_t) + 81 * sizeof(wlan_link_can_frame_t));
  too_many[0] = 81;
  CHECK (can_bridge_exchange (too_many.data (), (uint32_t) too_many.size (), response, sizeof(response)) == 0);

  CHECK (! can_bridge_active); // nothing activated by a refused request

  std::vector<wlan_link_can_frame_t> invalid = { make_frame (0x800, 8, 0) };
  exchange_result result = exchange (invalid);
  CHECK (result.header.status == WLAN_LINK_CAN_STATUS_INVALID);
  CHECK (result.header.rejected == 1);
  CHECK (CAN_driver.sent.empty ());
}

static void overflow (void)
{
  exchange ({});
  for (unsigned i = 0; i < 130; ++i)
    can_bridge_tap (make_packet ((uint16_t) i, 0), 0);

  exchange_result small = exchange ({}, sizeof(wlan_link_can_exchange_response_t) + 10 * sizeof(wlan_link_can_frame_t));
  CHECK (small.header.frame_count == 10);
  CHECK (small.header.status == WLAN_LINK_CAN_STATUS_MORE_PENDING);
  CHECK (small.header.dropped == 2);

  exchange_result rest = exchange ({});
  CHECK (rest.header.frame_count == 118);
  CHECK (rest.header.status == 0);
  if (rest.frames.size () == 118)
    CHECK (rest.frames[117].id == 127);
}

static void idle_timeout (void)
{
  exchange ({});
  can_bridge_tap (make_packet (0x120, 0), 0); // left over when the client goes away

  host_advance_us (1999000);
  CHECK (! can_bridge_check_idle ());
  host_advance_us (1000);
  CHECK (can_bridge_check_idle ());
  CHECK (! can_bridge_active);
  CHECK (! can_bridge_check_idle ());

  can_bridge_tap (make_packet (0x121, 0), 0); // inactive: ignored
  exchange_result result = exchange ({});
  CHECK (can_bridge_active);
  CHECK (result.header.frame_count == 0);
  CHECK (result.header.dropped == 0);
}

int main (int argc, char **argv)
{
  struct { const char *name; void (*run) (void); } scenarios[] = {
    { "capture", capture },
    { "send_in_order", send_in_order },
    { "rate_limit", rate_limit },
    { "locked", locked },
    { "bus_busy", bus_busy },
    { "malformed", malformed },
    { "overflow", overflow },
    { "idle_timeout", idle_timeout },
  };
  if (argc != 2)
    {
      fprintf (stderr, "usage: %s <scenario>\n", argv[0]);
      return 2;
    }
  for (auto &scenario : scenarios)
    if (strcmp (argv[1], scenario.name) == 0)
      {
	scenario.run ();
	printf ("%s: %s\n", scenario.name, failures == 0 ? "passed" : "FAILED");
	return failures == 0 ? 0 : 1;
      }
  fprintf (stderr, "unknown scenario %s\n", argv[1]);
  return 2;
}
