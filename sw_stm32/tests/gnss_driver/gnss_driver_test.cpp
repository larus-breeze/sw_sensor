// Runs the real GNSS_driver.cpp + GNSS.cpp on the host against a recording of
// a ZED-X20D (NAV-PVT + NAV-DAHEADING, 10 Hz) and checks what reaches the
// communicator: every NAV-PVT once, nothing stale, heading only from the
// NAV-DAHEADING of the same epoch.
#include "sim_data.h"
#include "stm32f4xx_hal.h"
#include "GNSS.h"
#include "GNSS_driver.h"
#include "signal_flight_event.h"
#include "communicator.h"
#include "sim.h"
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <set>

// as in communicator.cpp
D_GNSS_coordinates_t coordinates;
volatile uint32_t GNSS_activity_counter;
reminder_flag GNSS_new_data_ready;
Mutex GNSS_data_guard;
extern int32_t D_GNSS_baseline_mm;  // GNSS.cpp
GNSS_type GNSS (coordinates);

namespace
{
unsigned events_timeout_half, events_timeout_full, events_data_error;
struct clock_sync_t
{
  uint64_t time_us;  // local time passed to set_TOW()
  uint32_t time_key; // epoch of the NAV-PVT it was set from
  int32_t time_TOW;  // the time of week it was set to
  bool recovered;    // NAV-PVT decoded after a full-transfer timeout
};
std::vector<clock_sync_t> clock_syncs;
}


void signal_logger_event (uint32_t event)
{
  if ((event & 0xff) != DEBUGGER_DATA)
    return;
  // debug_points in signal_flight_event.h; numeric, as older library
  // versions don't define them (and their drivers don't send them)
  switch ((event >> 8) & 0xff)
    {
    case 1: ++events_timeout_half; break; // GNSS_TIMEOUT_HALF
    case 2: ++events_timeout_full; break; // GNSS_TIMEOUT_FULL
    case 3: ++events_data_error; break;   // GNSS_DATA_ERROR
    }
}

std::vector<recorded_message_t> read_recording (const std::string &path)
{
  std::vector<recorded_message_t> messages;
  std::ifstream in (path, std::ios::binary);
  if (! in)
    {
      std::fprintf (stderr, "cannot open %s\n", path.c_str ());
      std::exit (2);
    }
  while (true)
    {
      uint8_t header[6];
      if (! in.read ((char *) header, sizeof(header)))
	{
	  if (in.gcount () != 0)
	    {
	      std::fprintf (stderr, "%s: truncated record header\n", path.c_str ());
	      std::exit (2);
	    }
	  break; // end of file after a complete record
	}
      recorded_message_t m;
      m.time_us = header[0] | (header[1] << 8) | (header[2] << 16) | ((uint32_t) header[3] << 24);
      m.bytes.resize (header[4] | (header[5] << 8));
      if (! in.read ((char *) m.bytes.data (), m.bytes.size ()))
	{
	  std::fprintf (stderr, "%s: truncated record\n", path.c_str ());
	  std::exit (2);
	}
      messages.push_back (m);
    }
  return messages;
}

std::vector<sim_byte_t> uart_bytes (const std::vector<recorded_message_t> &messages, unsigned baud)
{
  std::vector<sim_byte_t> bytes;
  double byte_time_us = 10e6 / baud; // start + 8 data + stop bit
  double t = 0.0;
  for (const recorded_message_t &m : messages)
    {
      if (t < (double) m.time_us)
	t = (double) m.time_us;
      for (uint8_t b : m.bytes)
	{
	  t += byte_time_us;
	  bytes.push_back ({ (uint64_t) std::llround (t), b });
	}
    }
  return bytes;
}

namespace
{
struct published_t
{
  uint64_t time_us;
  uint32_t time_key; // ms of day from the coordinates
  bool heading;
  float heading_rad;
};
std::vector<published_t> published;

uint32_t time_key (unsigned h, unsigned m, unsigned s, int32_t nano)
{
  return ((h * 60 + m) * 60 + s) * 1000 + (int32_t) std::lround (nano / 1e6);
}

void communicator_poll (uint64_t now_us)
{
  if (! GNSS_new_data_ready.test_and_reset ())
    return;
  published.push_back ({ now_us,
      time_key (coordinates.hour, coordinates.minute, coordinates.second, coordinates.nano),
      (coordinates.sat_fix_type & SAT_HEADING) != 0, coordinates.relPosHeading });
}

template <typename T> T get (const std::vector<uint8_t> &b, size_t payload_offset)
{
  T value;
  std::memcpy (&value, b.data () + 6 + payload_offset, sizeof(T));
  return value;
}

// NAV-DAHEADING (0x01 0x45) payload: relPosLength at 20 (mm), flags at 56
const size_t DAH_LENGTH = 20, DAH_FLAGS = 56;

// The heading GNSS.cpp may accept, written down independently of it:
// heading valid and the carrier-phase ambiguities fixed (carrSoln 2, flags bits 3..4),
// or the baseline within 100 mm of the configured length (if one is configured)
bool heading_plausible (const std::vector<uint8_t> &dah, int32_t baseline_mm)
{
  uint32_t flags = get<uint32_t> (dah, DAH_FLAGS);
  if ((flags & 0x40) == 0)
    return false;
  if ((flags & 0x18) == 0x10)
    return true;
  int32_t length = std::abs (get<int32_t> (dah, DAH_LENGTH));
  return baseline_mm > 0 && std::abs (length - baseline_mm) <= 100;
}

// set carrSoln = fixed in a NAV-DAHEADING with a valid heading, and its checksum
void force_carrier_fixed (std::vector<uint8_t> &dah)
{
  uint32_t flags = get<uint32_t> (dah, DAH_FLAGS);
  if ((flags & 0x40) == 0)
    return;
  flags = (flags & ~0x18u) | 0x10u;
  std::memcpy (dah.data () + 6 + DAH_FLAGS, &flags, sizeof(flags));
  uint8_t a = 0, b = 0;
  for (size_t i = 2; i + 2 < dah.size (); ++i)
    {
      a = (uint8_t) (a + dah[i]);
      b = (uint8_t) (b + a);
    }
  dah[dah.size () - 2] = a;
  dah[dah.size () - 1] = b;
}

unsigned failures;
void check (bool ok, const char *what)
{
  std::printf ("%s %s\n", ok ? "PASS" : "FAIL", what);
  if (! ok)
    ++failures;
}
}

void test_set_TOW (int32_t time_TOW, uint64_t local_time_us)
{
  // GNSS.cpp sets the coordinates' time before the clock
  static unsigned timeouts;
  bool recovered = events_timeout_full != timeouts;
  timeouts = events_timeout_full;
  clock_syncs.push_back ({ local_time_us, time_key (coordinates.hour, coordinates.minute, coordinates.second, coordinates.nano), time_TOW,
      recovered });
}

int main (int argc, char **argv)
{
  if (argc < 2)
    {
      std::fprintf (stderr, "usage: %s RECORDING [--heading-delay-ms N] [--min-heading-percent N] [--max-clock-error-ms N]"
		    " [--baseline-mm N] [--force-carrier-fixed] [--task-latency-us N] [-v]\n", argv[0]);
      return 2;
    }
  std::vector<recorded_message_t> messages = read_recording (argv[1]);
  bool verbose = false;
  int dah_delay_ms = -1; // < 0: timing as recorded
  unsigned min_heading_percent = 95;
  int max_clock_error_ms = 4;
  const int max_clock_scatter_us = 100;
  bool carrier_fixed = false;
  for (int i = 2; i < argc; ++i)
    if (std::strcmp (argv[i], "-v") == 0)
      verbose = true;
    else if ((std::strcmp (argv[i], "--baseline-mm") == 0) && (i + 1 < argc))
      D_GNSS_baseline_mm = std::atoi (argv[++i]); // as the communicator sets it from ANT_BASELENGTH
    else if ((std::strcmp (argv[i], "--task-latency-us") == 0) && (i + 1 < argc))
      sim_set_task_latency_us ((unsigned) std::atoi (argv[++i]));
    else if (std::strcmp (argv[i], "--force-carrier-fixed") == 0)
      carrier_fixed = true;
    else if ((std::strcmp (argv[i], "--heading-delay-ms") == 0) && (i + 1 < argc))
      dah_delay_ms = std::atoi (argv[++i]);
    else if ((std::strcmp (argv[i], "--min-heading-percent") == 0) && (i + 1 < argc))
      min_heading_percent = (unsigned) std::atoi (argv[++i]);
    else if ((std::strcmp (argv[i], "--max-clock-error-ms") == 0) && (i + 1 < argc))
      max_clock_error_ms = std::atoi (argv[++i]);
  if (dah_delay_ms >= 0)
    {
      // send each NAV-DAHEADING this long after the start of the NAV-PVT of
      // its epoch, to probe the timeouts of the driver
      uint64_t pvt_time_us = 0;
      uint32_t pvt_itow = 0;
      for (recorded_message_t &m : messages)
	if (m.bytes[3] == 0x07)
	  {
	    pvt_time_us = m.time_us;
	    pvt_itow = get<uint32_t> (m.bytes, 0);
	  }
	else if (get<uint32_t> (m.bytes, 4) == pvt_itow)
	  m.time_us = pvt_time_us + 1000ull * dah_delay_ms;
    }
  // The recording has a poor sky view: float or no carrier solution throughout.
  // Tests of the epoch pairing pretend the ambiguities were fixed.
  if (carrier_fixed)
    for (recorded_message_t &m : messages)
      if (m.bytes[3] == 0x45)
	force_carrier_fixed (m.bytes);

  // reference: the epochs in the recording
  std::map<uint32_t, uint32_t> pvt_time_key_by_itow;
  std::map<uint32_t, uint32_t> itow_by_time_key;
  std::map<uint32_t, float> valid_heading_by_itow; // rad, as GNSS.cpp converts it
  for (const recorded_message_t &m : messages)
    if (m.bytes[3] == 0x07)
      {
	uint32_t itow = get<uint32_t> (m.bytes, 0);
	uint32_t key = time_key (get<uint8_t> (m.bytes, 8), get<uint8_t> (m.bytes, 9),
				 get<uint8_t> (m.bytes, 10), get<int32_t> (m.bytes, 16));
	pvt_time_key_by_itow[itow] = key;
	itow_by_time_key[key] = itow;
      }
    else if (m.bytes[3] == 0x45 && heading_plausible (m.bytes, D_GNSS_baseline_mm))
      valid_heading_by_itow[get<uint32_t> (m.bytes, 4)] =
	  (float) get<int32_t> (m.bytes, 24) * 1.745329252e-7f;

  if (pvt_time_key_by_itow.empty ())
    {
      std::fprintf (stderr, "%s: no NAV-PVT in the recording\n", argv[1]);
      return 2;
    }

  std::vector<sim_byte_t> bytes = uart_bytes (messages, 115200);
  std::map<uint32_t, uint64_t> pvt_end_us_by_time_key; // last byte of each NAV-PVT on the UART
  {
    size_t n = 0;
    for (const recorded_message_t &m : messages)
      {
	n += m.bytes.size ();
	if (m.bytes[3] == 0x07)
	  pvt_end_us_by_time_key[pvt_time_key_by_itow[get<uint32_t> (m.bytes, 0)]] = bytes[n - 1].time_us;
      }
  }
  sim_reset (bytes, communicator_poll);
  GNSS_configuration_t gnss = GNSS_X20D;
  try
    {
      USART_3_runnable (&gnss);
    }
  catch (const sim_end_of_data &)
    {
    }

  // evaluate
  unsigned unknown = 0, repeated = 0, backwards = 0, heading_wrong = 0, heading_missing = 0;
  std::set<uint32_t> seen;
  std::set<uint32_t> heading_delivered; // epochs that arrived with their own valid heading
  uint32_t previous_key = 0;
  for (const published_t &p : published)
    {
      auto it = itow_by_time_key.find (p.time_key);
      if (it == itow_by_time_key.end ())
	{
	  ++unknown;
	  continue;
	}
      if (seen.count (p.time_key))
	++repeated;
      if (p.time_key < previous_key)
	++backwards;
      seen.insert (p.time_key);
      previous_key = p.time_key;

      auto h = valid_heading_by_itow.find (it->second);
      if (p.heading)
	{
	  if (h == valid_heading_by_itow.end () || std::fabs (h->second - p.heading_rad) > 1e-6f)
	    {
	      ++heading_wrong;
	      if (verbose)
		{
		  long source = -1;
		  for (auto &v : valid_heading_by_itow)
		    if (std::fabs (v.second - p.heading_rad) <= 1e-6f)
		      source = v.first;
		  std::printf ("  epoch iTOW %u: heading from iTOW %ld\n", it->second, source);
		}
	    }
	  else
	    heading_delivered.insert (it->second);
	}
      else if (h != valid_heading_by_itow.end ())
	++heading_missing;
    }
  unsigned epochs = pvt_time_key_by_itow.size ();
  unsigned with_heading = valid_heading_by_itow.size ();
  std::printf ("recording: %u NAV-PVT epochs, %u with a plausible NAV-DAHEADING (baseline %d mm%s)\n", epochs, with_heading,
	       (int) D_GNSS_baseline_mm, carrier_fixed ? ", carrier fixed forced" : "");
  std::printf ("published: %zu records, %zu different epochs; heading missing in %u, from another epoch in %u\n",
	       published.size (), seen.size (), heading_missing, heading_wrong);
  std::printf ("driver events: %u half timeouts, %u full timeouts, %u data errors\n",
	       events_timeout_half, events_timeout_full, events_data_error);

  char text[120];
  check (unknown == 0, "every published record is a NAV-PVT of the recording");
  std::snprintf (text, sizeof(text), "no stale record published again (%u repeated)", repeated);
  check (repeated == 0, text);
  check (backwards == 0, "records in time order");
  std::snprintf (text, sizeof(text), "at least 98%% of the epochs published (%.1f%%)", 100.0 * seen.size () / epochs);
  check (seen.size () * 100 >= epochs * 98u, text);
  std::snprintf (text, sizeof(text), "heading only from the NAV-DAHEADING of the same epoch (%u wrong)", heading_wrong);
  check (heading_wrong == 0, text);
  // unpublished epochs count as missing headings
  std::snprintf (text, sizeof(text), "heading in at least %u%% of the epochs that have one (%.1f%%)", min_heading_percent,
		 with_heading ? 100.0 * heading_delivered.size () / with_heading : 100.0);
  check (heading_delivered.size () * 100 >= with_heading * min_heading_percent, text);

  // The timestamp clock is set from every NAV-PVT, GNSS_PACKET_DELAY_MS (8 ms)
  // ahead of the epoch, which fits decoding right after a NAV-DAHEADING that
  // follows directly (68 bytes, 6 ms). A NAV-PVT used only after the
  // full-transfer timeout must not shift the clock (time stamps of pressure
  // samples and events). Clock error: time of the call minus the time the clock
  // is set ahead of the epoch, relative to the end of the NAV-PVT on the UART.
  int64_t worst_error_ms = 0;
  unsigned recovered = 0;
  for (const clock_sync_t &c : clock_syncs)
    {
      auto e = pvt_end_us_by_time_key.find (c.time_key);
      if (! c.recovered || e == pvt_end_us_by_time_key.end ())
	continue;
      const int64_t ms_per_day = 86400000;
      int64_t ahead_ms = ((c.time_TOW % ms_per_day) - (int64_t) c.time_key + ms_per_day) % ms_per_day;
      int64_t error_ms = std::llround (((int64_t) c.time_us - (int64_t) e->second) / 1000.0) - ahead_ms;
      if (std::llabs (error_ms) > std::llabs (worst_error_ms))
	worst_error_ms = error_ms;
      ++recovered;
    }
  std::snprintf (text, sizeof(text), "clock set from a recovered NAV-PVT within %d ms (worst %lld ms of %u)",
		 max_clock_error_ms, (long long) worst_error_ms, recovered);
  check (std::llabs (worst_error_ms) <= max_clock_error_ms, text);

  // The local time belonging to an epoch must not depend on when the task ran or whether
  // a timeout came first: same distance to the last byte of the NAV-PVT for every epoch.
  int64_t min_us = INT64_MAX, max_us = INT64_MIN;
  for (const clock_sync_t &c : clock_syncs)
    {
      auto e = pvt_end_us_by_time_key.find (c.time_key);
      if (e == pvt_end_us_by_time_key.end ())
	continue;
      int64_t distance_us = (int64_t) c.time_us - (int64_t) e->second;
      min_us = std::min (min_us, distance_us);
      max_us = std::max (max_us, distance_us);
    }
  std::snprintf (text, sizeof(text), "clock set from the reception time, scatter %lld us in %zu epochs (at most %d)",
		 (long long) (max_us - min_us), clock_syncs.size (), max_clock_scatter_us);
  check (! clock_syncs.empty () && (max_us - min_us <= max_clock_scatter_us), text);
  return failures ? 1 : 0;
}
