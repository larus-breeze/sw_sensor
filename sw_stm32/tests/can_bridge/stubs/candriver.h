// Host stub: the transmit side of the CAN driver as seen by CAN_bridge.cpp.
// Frames handed to send() are recorded; host_mailboxes_busy_polls makes
// tx_mailboxes_empty() report busy that many times (each poll advances the
// simulated time by 50 us), a negative value means forever. send() sets it
// to host_busy_polls_after_send, the time a frame occupies its mailbox, and
// counts frames handed over while another one is still pending, or while
// the scheduler runs (CAN_task, also a sender, could preempt).
#pragma once
#include <vector>
#include "generic_CAN_driver.h"

extern int host_mailboxes_busy_polls;
extern int host_busy_polls_after_send;
extern int host_sent_while_pending;
extern bool host_scheduler_suspended;
extern int host_sent_while_scheduler_running;
extern bool host_driver_locked; // after a bus error, see can_driver_t::ready()
void host_advance_us (unsigned us);

class can_driver_t
{
public:
  bool ready (void) const { return ! host_driver_locked; }
  bool send (const CANpacket &packet, uint32_t)
  {
    if (host_driver_locked)
      return true; // like the real driver: dropped, but reported as sent
    if (host_mailboxes_busy_polls != 0)
      ++host_sent_while_pending;
    if (! host_scheduler_suspended)
      ++host_sent_while_scheduler_running; // CAN_task could preempt
    sent.push_back (packet);
    host_mailboxes_busy_polls = host_busy_polls_after_send;
    return true;
  }
  bool tx_mailboxes_empty (void) const
  {
    if (host_mailboxes_busy_polls == 0)
      return true;
    if (host_mailboxes_busy_polls > 0)
      --host_mailboxes_busy_polls;
    host_advance_us (50);
    return false;
  }
  std::vector<CANpacket> sent;
};

extern can_driver_t CAN_driver;
