// Host test of the time-of-week clock control (Communication/TOW_clock_control.h).
//
// Simulates the sensor: a local clock with a frequency error (ppm), IMU samples
// every 10 ms of local time stamped with get_TOW(), and NAV-PVT epochs every
// 100 ms of GNSS time whose processing (set_TOW()) is delayed by
// GNSS_PACKET_DELAY_MS plus a random jitter, as observed on the sensor.
// The clock control must keep the IMU time steps at 9..11 ms, never let them run
// backwards and keep the clock close to the GNSS time on average.

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cmath>
#include <random>
#include <vector>
#include "TOW_clock_control.h"

namespace
{
const int64_t MS_PER_WEEK = 604800000;
const int64_t PACKET_DELAY_MS = 8; // GNSS_PACKET_DELAY_MS in GNSS.cpp

struct scenario_t
{
  const char *name;
  double duration_s;
  double ppm;			// local clock frequency error
  double jitter_ms;		// NAV-PVT processing jitter, uniform 0 .. jitter_ms
  int64_t start_TOW_ms;		// GNSS time of week at the start
  double outage_start_s;	// no NAV-PVT from outage_start_s for outage_s
  double outage_s;
  double jump_at_s;		// GNSS time jumps by jump_ms at jump_at_s
  int64_t jump_ms;
  bool old_control;		// the clock set from every NAV-PVT, as before
};

struct result_t
{
  unsigned samples;
  unsigned bad_steps;		// IMU time steps outside 9..11 ms after settling
  int64_t min_step, max_step;	// IMU time steps after settling
  double mean_error;		// get_TOW() - GNSS time after settling
  double max_deviation;		// from the mean error
  uint32_t clock_steps;
  bool out_of_week;		// get_TOW() outside 0 .. MS_PER_WEEK after the first PVT of a week
};

int64_t wrap_week (int64_t ms) // into -MS_PER_WEEK / 2 .. MS_PER_WEEK / 2
{
  ms %= MS_PER_WEEK;
  if (ms > MS_PER_WEEK / 2)
    ms -= MS_PER_WEEK;
  if (ms < -MS_PER_WEEK / 2)
    ms += MS_PER_WEEK;
  return ms;
}

result_t run (const scenario_t &s, double settle_s)
{
  std::mt19937 random (4711);
  std::uniform_real_distribution<double> jitter (0.0, s.jitter_ms);

  TOW_clock_control control = TOW_clock_control (); // zeroed, as in COMMON memory
  int32_t offset_ms = 0;
  const double boot_us = 12345678.0; // local clock at the start (not synchronized)

  // GNSS time (us, from the start) -> local clock (us)
  auto local_us = [&] (double gnss_us) { return (uint64_t) (boot_us + gnss_us * (1.0 + s.ppm * 1e-6)); };
  auto get_TOW = [&] (uint64_t local) { return (int32_t) ((uint32_t) (int32_t) (local / 1000) - (uint32_t) offset_ms); };

  result_t r = { 0, 0, INT64_MAX, INT64_MIN, 0.0, 0.0, 0, false };
  std::vector<double> errors;
  std::vector<double> settled_from; // GNSS times after which samples count (after outage, jump)
  int64_t last_TOW = 0;
  bool have_last = false;

  double next_pvt_us = 0.0, pending_pvt_us = -1.0, pending_TOW = 0.0, pending_time_us = 0.0;
  double next_imu_local_us = boot_us + 3300.0; // IMU sample phase unrelated to the GNSS epochs
  const double end_us = s.duration_s * 1e6;

  while (true)
    {
      // GNSS time of the next IMU sample (inverse of local_us)
      double imu_us = (next_imu_local_us - boot_us) / (1.0 + s.ppm * 1e-6);
      if (imu_us > end_us)
	break;

      // schedule the processing of the next NAV-PVT
      while (pending_pvt_us < 0.0 && next_pvt_us <= imu_us + 200000.0)
	{
	  double epoch_us = next_pvt_us;
	  next_pvt_us += 100000.0;
	  bool outage = epoch_us >= s.outage_start_s * 1e6 && epoch_us < (s.outage_start_s + s.outage_s) * 1e6;
	  if (outage)
	    continue;
	  double jump = epoch_us >= s.jump_at_s * 1e6 ? (double) s.jump_ms : 0.0;
	  pending_TOW = (double) s.start_TOW_ms + epoch_us / 1000.0 + jump; // epoch time, GNSS time of week
	  pending_time_us = epoch_us + (PACKET_DELAY_MS + jitter (random)) * 1000.0;
	  pending_pvt_us = epoch_us;
	}

      if (pending_pvt_us >= 0.0 && pending_time_us <= imu_us)
	{ // set_TOW() in GNSS.cpp: epoch time + GNSS_PACKET_DELAY_MS, modulo week
	  int32_t TOW_now = (int32_t) (((int64_t) std::llround (pending_TOW) + PACKET_DELAY_MS) % MS_PER_WEEK);
	  uint64_t local = local_us (pending_time_us);
	  if (s.old_control)
	    offset_ms = (int32_t) ((uint32_t) (int32_t) (local / 1000) - (uint32_t) TOW_now);
	  else
	    offset_ms = control.update (local, TOW_now, offset_ms);
	  pending_pvt_us = -1.0;
	  continue;
	}

      // IMU sample
      uint64_t local = (uint64_t) next_imu_local_us;
      next_imu_local_us += 10000.0;
      int32_t TOW = get_TOW (local);
      double jump = imu_us >= s.jump_at_s * 1e6 ? (double) s.jump_ms : 0.0;
      double gnss_TOW_ms = (double) s.start_TOW_ms + imu_us / 1000.0 + jump;
      double error = (double) wrap_week ((int64_t) TOW - (int64_t) std::floor (gnss_TOW_ms));

      bool first_pvt_seen = control.get_steps () > 0 || s.old_control;
      bool settled = imu_us > settle_s * 1e6
	  && ! (imu_us >= s.outage_start_s * 1e6 && imu_us < (s.outage_start_s + s.outage_s + settle_s) * 1e6)
	  && ! (imu_us >= s.jump_at_s * 1e6 && imu_us < (s.jump_at_s + settle_s) * 1e6);

      if (first_pvt_seen && have_last)
	{
	  int64_t step = wrap_week ((int64_t) TOW - last_TOW);
	  // the GNSS week ends: one step, when the first PVT of the new week resets the clock
	  bool week_end = (int64_t) TOW < last_TOW - MS_PER_WEEK / 2;
	  if (settled && ! week_end)
	    {
	      r.min_step = std::min (r.min_step, step);
	      r.max_step = std::max (r.max_step, step);
	      if (step < 9 || step > 11)
		++r.bad_steps;
	    }
	}
      // before the first PVT of a new week the clock may run beyond the week end
      double since_week_start_ms = std::fmod (gnss_TOW_ms, (double) MS_PER_WEEK);
      if (first_pvt_seen && since_week_start_ms > 200.0 && (TOW < 0 || (int64_t) TOW >= MS_PER_WEEK))
	r.out_of_week = true;
      if (settled)
	errors.push_back (error);
      last_TOW = TOW;
      have_last = first_pvt_seen;
    }

  r.samples = (unsigned) errors.size ();
  double sum = 0.0;
  for (double e : errors)
    sum += e;
  r.mean_error = errors.empty () ? 0.0 : sum / (double) errors.size ();
  for (double e : errors)
    r.max_deviation = std::max (r.max_deviation, std::fabs (e - r.mean_error));
  r.clock_steps = control.get_steps ();
  return r;
}

unsigned failures;
void check (bool ok, const char *scenario, const char *what)
{
  std::printf ("  %s %s: %s\n", ok ? "PASS" : "FAIL", scenario, what);
  if (! ok)
    ++failures;
}
}

int main ()
{
  const int64_t week_end = MS_PER_WEEK - 60000; // 60 s before the end of the GNSS week
  const scenario_t scenarios[] =
    { // name			duration ppm  jitter TOW       outage     jump        old
      { "nominal 20 ppm",	600,	 20,  10,    3600000,  1e9, 0,    1e9, 0,     false },
      { "fast clock 50 ppm",	600,	 50,  10,    3600000,  1e9, 0,    1e9, 0,     false },
      { "slow clock -50 ppm",	600,	-50,  10,    3600000,  1e9, 0,    1e9, 0,     false },
      { "large jitter 20 ms",	600,	 20,  20,    3600000,  1e9, 0,    1e9, 0,     false },
      { "outage 10 min",	1200,	 50,  10,    3600000,  60,  600,  1e9, 0,     false },
      { "week rollover",	120,	 20,  10,    week_end, 1e9, 0,    1e9, 0,     false },
      { "GNSS time jump",	120,	 20,  10,    3600000,  1e9, 0,    60,  200,   false },
      { "old: set every PVT",	600,	 20,  10,    3600000,  1e9, 0,    1e9, 0,     true  },
    };
  const double settle_s = 15.0;

  for (const scenario_t &s : scenarios)
    {
      result_t r = run (s, settle_s);
      std::printf ("%-20s %u samples, IMU steps %lld..%lld ms (%u outside 9..11), error mean %.2f ms, max deviation %.2f ms, clock steps %u\n",
		   s.name, r.samples, (long long) r.min_step, (long long) r.max_step, r.bad_steps, r.mean_error, r.max_deviation,
		   r.clock_steps);
      if (s.old_control)
	{ // documents the problem solved here
	  check (r.bad_steps > r.samples / 20, s.name, "the old control makes the IMU time stamps jump");
	  continue;
	}
      char text[120];
      check (r.bad_steps == 0 && r.min_step >= 9 && r.max_step <= 11, s.name, "IMU time steps 9..11 ms after settling");
      // the processing delay is jitter / 2 on average: the clock lags by that
      std::snprintf (text, sizeof(text), "mean error %.2f ms within 1.5 ms of the mean jitter", r.mean_error);
      check (std::fabs (r.mean_error + s.jitter_ms / 2.0) <= 1.5, s.name, text);
      std::snprintf (text, sizeof(text), "error within 2.5 ms of its mean (max %.2f ms)", r.max_deviation);
      check (r.max_deviation <= 2.5, s.name, text);
      check (! r.out_of_week, s.name, "get_TOW() within the week after its first NAV-PVT");
      unsigned expected_steps = s.jump_ms != 0 || s.start_TOW_ms == week_end ? 2 : 1;
      std::snprintf (text, sizeof(text), "clock steps: %u (first fix%s)", r.clock_steps,
		     expected_steps == 2 ? " and the jump / week end" : " only");
      check (r.clock_steps == expected_steps, s.name, text);
    }
  std::printf ("%s\n", failures ? "FAILED" : "all tests passed");
  return failures ? 1 : 0;
}
