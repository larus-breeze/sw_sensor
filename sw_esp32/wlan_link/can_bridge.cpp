/** *****************************************************************************
 * @file    can_bridge.cpp
 * @brief   CAN bus <-> WiFi TCP bridge (SLCAN / Lawicel ASCII protocol)
 *
 * See the doc comment in can_bridge.h. Supports the subset of SLCAN that
 * python-can's "slcan" interface and Linux slcand use: S8 (the bus runs at
 * 1 Mbit/s, fixed), O, L, C, t, Z, V, N, F. 29-bit and RTR frames are not
 * supported by the sensor's CAN driver.
 *
 * @license This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#include "can_bridge.h"
#include <errno.h>
#include <WiFi.h>
#include <lwip/sockets.h>
#include "wlan_link_client.h"
#include "wlan_link_protocol.h"

#define CAN_BRIDGE_MAX_CLIENTS          2
// The STM32 buffers WLAN_LINK_CAN_MAX_CAPTURED frames, a full 1 Mbit/s bus
// fills that in ~20 ms.
#define CAN_BRIDGE_POLL_INTERVAL_MS    10u
#define CAN_BRIDGE_LINK_RETRY_MS     1000u // after a link failure or an STM32 without CAN_EXCHANGE
#define CAN_BRIDGE_SEND_QUEUE         160u // >= two sw_tools/can_sw_update blocks (75 frames)
#define CAN_BRIDGE_LINE_MAX            32u // longest command: 't' + 3 + 1 + 16 + '\r'
// one received frame on the wire: 'T' + 8 + 1 + 16 + 4 (timestamp) + '\r'
#define CAN_BRIDGE_MAX_LINE_OUT        31u
// Per-client output buffer: rides out short WiFi stalls (lwIP's own send
// buffer is only TCP_SND_BUF = 5744 bytes). Captured frames may fill it up
// to CAN_BRIDGE_REPLY_RESERVE, so command replies ('z' acks) always fit.
#define CAN_BRIDGE_OUT_BUFFER       16384u
#define CAN_BRIDGE_REPLY_RESERVE      512u
#define CAN_BRIDGE_STALL_TIMEOUT_MS  5000u // no send progress: drop the client

#define SLCAN_OK     "\r"
#define SLCAN_ERROR  "\a"

struct SlcanClient
{
  WiFiClient tcp;
  char line[CAN_BRIDGE_LINE_MAX];
  uint8_t lineLength;
  bool overlong;    //!< rest of an overlong line is discarded
  bool open;        //!< O or L received: frames are delivered
  bool listenOnly;  //!< opened with L: sending refused
  bool timestamps;  //!< Z1
  char *out;        //!< CAN_BRIDGE_OUT_BUFFER bytes, heap: .bss (DRAM) has no room
  size_t outLength;
  unsigned long lastProgressMs; //!< last send progress, or when out became non-empty
};

static WiFiServer server (CAN_BRIDGE_TCP_PORT);
static SlcanClient clients[CAN_BRIDGE_MAX_CLIENTS];

//!< frames from clients, sent with the next CAN_EXCHANGE in this order
static wlan_link_can_frame_t sendQueue[CAN_BRIDGE_SEND_QUEUE];
static unsigned sendQueueHead;
static unsigned sendQueueCount;

static wlan_link_can_frame_t exchangeSend[WLAN_LINK_CAN_MAX_SEND];
static wlan_link_can_frame_t exchangeCaptured[WLAN_LINK_CAN_MAX_CAPTURED];

static unsigned long lastExchangeMs;
static unsigned long linkRetryAtMs;
static unsigned long sendHoldUntilMs; //!< after RATE_LIMITED: let the STM32's token bucket refill
static bool linkBackoff;
static bool morePending;

void setupCanBridge (void)
{
  for (SlcanClient &client : clients)
    client.out = (char *) malloc (CAN_BRIDGE_OUT_BUFFER); // slot unused if this fails
  server.begin ();
  server.setNoDelay (true);
}

//!< Only for abnormal drops, an orderly close by the client isn't logged.
static void dropClient (SlcanClient &client, const char *reason)
{
  unsigned long now = millis (); // same prefix as WLAN_LOG()
  Serial.printf ("[%lu.%03lu] CAN bridge: client dropped, %s\n", now / 1000, now % 1000, reason);
  client.tcp.stop ();
}

//!< Never blocks: WiFiClient::write() waits up to 10 x 1 s for a full send
//!< buffer, which would stall the whole loop(), and may then give up with a
//!< truncated SLCAN record. Data goes to the client's own buffer instead,
//!< flushOut() passes it on. Only whole records are queued; a captured frame
//!< that doesn't fit is dropped (like a USB adapter on overflow), a reply
//!< that doesn't fit drops the client.
static void queueOut (SlcanClient &client, const char *data, size_t length, bool isReply)
{
  size_t limit = isReply ? CAN_BRIDGE_OUT_BUFFER : CAN_BRIDGE_OUT_BUFFER - CAN_BRIDGE_REPLY_RESERVE;
  if (client.outLength + length > limit)
    {
      if (isReply)
        dropClient (client, "output buffer full");
      return;
    }
  if (client.outLength == 0)
    client.lastProgressMs = millis ();
  memcpy (client.out + client.outLength, data, length);
  client.outLength += length;
}

//!< A client is dropped on a socket error or when it took nothing for
//!< CAN_BRIDGE_STALL_TIMEOUT_MS, not when lwIP's send buffer is full for a
//!< moment. queueOut() drops it too when a reply doesn't fit.
static void flushOut (SlcanClient &client)
{
  int fd = client.tcp.fd ();
  if ((client.outLength == 0) || (fd < 0))
    return;
  int sent = ::send (fd, client.out, client.outLength, MSG_DONTWAIT);
  if (sent > 0)
    {
      client.outLength -= (size_t) sent;
      memmove (client.out, client.out + sent, client.outLength);
      client.lastProgressMs = millis ();
    }
  else if ((sent < 0) && ((errno == EPIPE) || (errno == ECONNRESET) || (errno == ENOTCONN)))
    client.tcp.stop (); // the client went away
  else if ((sent < 0) && (errno != EAGAIN) && (errno != EWOULDBLOCK))
    dropClient (client, strerror (errno));
  else if ((millis () - client.lastProgressMs) >= CAN_BRIDGE_STALL_TIMEOUT_MS)
    dropClient (client, "not reading for 5 s");
}

static void reply (SlcanClient &client, const char *text)
{
  queueOut (client, text, strlen (text), true);
}

//!< WiFiClient::connected() takes an orderly close (recv() == 0) for an
//!< open connection; without this a closed client keeps its slot.
static bool peerClosed (SlcanClient &client)
{
  int fd = client.tcp.fd ();
  uint8_t dummy;
  return (fd >= 0) && (::recv (fd, &dummy, 1, MSG_PEEK | MSG_DONTWAIT) == 0);
}

static int hexDigit (char c)
{
  if ((c >= '0') && (c <= '9'))
    return c - '0';
  if ((c >= 'A') && (c <= 'F'))
    return c - 'A' + 10;
  if ((c >= 'a') && (c <= 'f'))
    return c - 'a' + 10;
  return -1;
}

static bool parseHex (const char *text, unsigned digits, uint32_t &value)
{
  value = 0;
  for (unsigned i = 0; i < digits; ++i)
    {
      int digit = hexDigit (text[i]);
      if (digit < 0)
        return false;
      value = (value << 4) | (uint32_t) digit;
    }
  return true;
}

//!< "tIIILDD.." -> frame; false if malformed
static bool parseStandardFrame (const char *line, unsigned length, wlan_link_can_frame_t &frame)
{
  uint32_t id, dlc;
  if ((length < 5) || ! parseHex (line + 1, 3, id) || ! parseHex (line + 4, 1, dlc))
    return false;
  if ((id > 0x7FFu) || (dlc > 8u) || (length != 5u + 2u * dlc))
    return false;

  memset (&frame, 0, sizeof(frame));
  frame.id = id;
  frame.dlc = (uint8_t) dlc;
  for (unsigned i = 0; i < dlc; ++i)
    {
      uint32_t byte;
      if (! parseHex (line + 5 + 2 * i, 2, byte))
        return false;
      frame.data[i] = (uint8_t) byte;
    }
  return true;
}

static void handleTransmit (SlcanClient &client, const char *line, unsigned length)
{
  wlan_link_can_frame_t frame;
  if (! client.open || client.listenOnly || (sendQueueCount >= CAN_BRIDGE_SEND_QUEUE)
      || ! parseStandardFrame (line, length, frame))
    {
      reply (client, SLCAN_ERROR);
      return;
    }
  sendQueue[(sendQueueHead + sendQueueCount) % CAN_BRIDGE_SEND_QUEUE] = frame;
  ++sendQueueCount;
  reply (client, "z" SLCAN_OK);
}

static void handleCommand (SlcanClient &client, const char *line, unsigned length)
{
  if (length == 0)
    {
      reply (client, SLCAN_OK);
      return;
    }
  switch (line[0])
    {
    case 'S':
      // the bus bitrate is the sensor's, only confirm a matching request
      reply (client, ((length == 2) && (line[1] == '8')) ? SLCAN_OK : SLCAN_ERROR);
      break;
    case 'O':
    case 'L':
      client.open = true;
      client.listenOnly = (line[0] == 'L');
      reply (client, SLCAN_OK);
      break;
    case 'C':
      client.open = false;
      reply (client, SLCAN_OK);
      break;
    case 'Z':
      client.timestamps = (length == 2) && (line[1] == '1');
      reply (client, SLCAN_OK);
      break;
    case 'M': // acceptance code/mask: everything is delivered
    case 'm':
      reply (client, SLCAN_OK);
      break;
    case 'V':
      reply (client, "V0101" SLCAN_OK);
      break;
    case 'N':
      reply (client, "NLRUS" SLCAN_OK);
      break;
    case 'F':
      reply (client, "F00" SLCAN_OK);
      break;
    case 't':
      handleTransmit (client, line, length);
      break;
    default: // T, r, R: 29-bit and RTR frames aren't supported
      reply (client, SLCAN_ERROR);
      break;
    }
}

//!< Stops while the send queue is full: the rest stays in the TCP receive
//!< buffer, so TCP flow control slows the sender down. Refusing the frame
//!< instead would lose it silently - slcand ignores the error reply.
static void readCommands (SlcanClient &client)
{
  while ((sendQueueCount < CAN_BRIDGE_SEND_QUEUE) && client.tcp.available ())
    {
      char c = (char) client.tcp.read ();
      if (c == '\n')
        continue; // some tools send CR LF
      if (c != '\r')
        {
          if (client.lineLength < sizeof(client.line))
            client.line[client.lineLength++] = c;
          else
            client.overlong = true;
          continue;
        }
      if (client.overlong)
        reply (client, SLCAN_ERROR);
      else
        handleCommand (client, client.line, client.lineLength);
      client.lineLength = 0;
      client.overlong = false;
    }
}

static void acceptClients (void)
{
  if (! server.hasClient ())
    return;
  for (SlcanClient &client : clients)
    if ((client.out != nullptr) && ! client.tcp.connected ())
      {
        client.tcp.stop ();
        client.tcp = server.accept ();
        client.tcp.setNoDelay (true);
        client.lineLength = 0;
        client.overlong = false;
        client.open = false;
        client.listenOnly = false;
        client.timestamps = false;
        client.outLength = 0;
        return;
      }
  WiFiClient rejected = server.accept (); // no free slot
  rejected.stop ();
}

static char hexChar (unsigned value)
{
  return "0123456789ABCDEF"[value & 0xF];
}

static unsigned formatFrame (const wlan_link_can_frame_t &frame, bool timestamp, char *out)
{
  unsigned n = 0;
  unsigned dlc = frame.dlc <= 8 ? frame.dlc : 8;
  if (frame.id > 0x7FFu)
    {
      out[n++] = 'T';
      for (int shift = 28; shift >= 0; shift -= 4)
        out[n++] = hexChar (frame.id >> shift);
    }
  else
    {
      out[n++] = 't';
      for (int shift = 8; shift >= 0; shift -= 4)
        out[n++] = hexChar (frame.id >> shift);
    }
  out[n++] = hexChar (dlc);
  for (unsigned i = 0; i < dlc; ++i)
    {
      out[n++] = hexChar (frame.data[i] >> 4);
      out[n++] = hexChar (frame.data[i]);
    }
  if (timestamp)
    {
      unsigned ms = frame.timestamp_ms % 60000u; // SLCAN timestamps wrap every minute
      for (int shift = 12; shift >= 0; shift -= 4)
        out[n++] = hexChar (ms >> shift);
    }
  out[n++] = '\r';
  return n;
}

static void deliverFrames (const wlan_link_can_frame_t *frames, unsigned count)
{
  if (count == 0)
    return;
  for (SlcanClient &client : clients)
    {
      if (! client.tcp.connected () || ! client.open)
        continue;
      char record[CAN_BRIDGE_MAX_LINE_OUT];
      for (unsigned i = 0; i < count; ++i)
        queueOut (client, record, formatFrame (frames[i], client.timestamps, record), false);
      flushOut (client);
    }
}

static void exchangeWithStm32 (void)
{
  unsigned toSend = sendQueueCount < WLAN_LINK_CAN_MAX_SEND ? sendQueueCount : WLAN_LINK_CAN_MAX_SEND;
  if ((long) (millis () - sendHoldUntilMs) < 0)
    toSend = 0; // rate limited a moment ago: only poll for captured frames
  for (unsigned i = 0; i < toSend; ++i)
    exchangeSend[i] = sendQueue[(sendQueueHead + i) % CAN_BRIDGE_SEND_QUEUE];
  // Taken off the queue even if the exchange fails: after the link's own
  // retries it is unknown whether they reached the bus, and sending a frame
  // twice is worse than losing it.
  sendQueueHead = (sendQueueHead + toSend) % CAN_BRIDGE_SEND_QUEUE;
  sendQueueCount -= toSend;

  wlan_link_can_exchange_response_t response;
  bool supported = false;
  lastExchangeMs = millis ();
  bool linkOk = wlanLink.canExchange (exchangeSend, (uint16_t) toSend, response, exchangeCaptured, supported);
  if (! linkOk || ! supported) // older STM32 builds NACK CAN_EXCHANGE
    {
      morePending = false;
      linkBackoff = true;
      linkRetryAtMs = millis () + CAN_BRIDGE_LINK_RETRY_MS;
      return;
    }

  morePending = (response.status & WLAN_LINK_CAN_STATUS_MORE_PENDING) != 0;
  // Rate-limited frames were never handed to the CAN controller and are the
  // tail of this request (the STM32 refuses all after the first failure):
  // put them back, they still sit in the queue's slots.
  if ((response.status & WLAN_LINK_CAN_STATUS_RATE_LIMITED) && (response.rejected <= toSend))
    {
      sendQueueHead = (sendQueueHead + CAN_BRIDGE_SEND_QUEUE - response.rejected) % CAN_BRIDGE_SEND_QUEUE;
      sendQueueCount += response.rejected;
      sendHoldUntilMs = millis () + CAN_BRIDGE_POLL_INTERVAL_MS;
    }
  deliverFrames (exchangeCaptured, response.frame_count);
}

void handleCanBridge (void)
{
  acceptClients ();

  bool anyClient = false;
  for (SlcanClient &client : clients)
    if (client.tcp.connected ())
      {
        readCommands (client); // may drop the client, see queueOut()
        flushOut (client);     // may drop the client too
        // pending output still goes out (half-closed sender), flushOut()
        // drops it if that fails. available(): readCommands() stops while the
        // send queue is full, and WiFiClient may still hold unread commands
        // in its own buffer although the socket already reports the close.
        if (peerClosed (client) && (client.outLength == 0) && (client.tcp.available () == 0))
          client.tcp.stop ();
        if (client.tcp.connected ())
          anyClient = true;
      }

  if (! anyClient)
    {
      // No polling then - the STM32 side stops capturing on its own. Frames
      // already acknowledged with 'z' still go out: a client may send and
      // close right away (echo ... | nc).
      morePending = false;
      if (sendQueueCount == 0)
        return;
    }

  unsigned long now = millis ();
  if (linkBackoff)
    {
      if ((long) (now - linkRetryAtMs) < 0)
        {
          sendQueueCount = 0; // the STM32 link is down, they cannot reach the bus
          return;
        }
      linkBackoff = false;
    }
  bool sendDue = (sendQueueCount > 0) && ((long) (now - sendHoldUntilMs) >= 0);
  if (morePending || sendDue || ((now - lastExchangeMs) >= CAN_BRIDGE_POLL_INTERVAL_MS))
    exchangeWithStm32 ();
}
