/***********************************************************************//**
 * @file		TOW_clock_control.h
 * @brief		feedback control of the time-of-week clock (get_TOW())
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/
#ifndef TOW_CLOCK_CONTROL_H_
#define TOW_CLOCK_CONTROL_H_

#include <stdint.h>

//! Synchronizes the time-of-week clock slowly to the GNSS time.
//!
//! Every NAV-PVT gives one measurement of the offset between the local clock and
//! the GNSS UTC time of week. Its arrival time scatters by several ms from epoch
//! to epoch, so taking each measurement as the new offset makes all time stamps
//! (IMU, pressure, events) jump at every GNSS epoch.
//!
//! Instead the measurements are low-pass filtered (running mean over the first
//! FILTER_LENGTH epochs, then a first order filter with gain 1 / FILTER_LENGTH),
//! and the clock offset is moved by at most 1 ms per measurement towards the
//! filtered value: time stamps never run backwards, 10 ms steps at 100 Hz become
//! 9 or 11 ms when the clock is adjusted. Errors larger than STEP_LIMIT_US
//! (first fix, long outage, end of the GNSS week) are corrected in one step.
//!
//! All state is zero-initialized: no constructor needed (COMMON memory).
class TOW_clock_control
{
public:
  enum
  {
    FILTER_LENGTH = 32,		//!< time constant in epochs: 3.2 s at 10 Hz
    STEP_LIMIT_US = 50000,	//!< larger errors are corrected at once
    HYSTERESIS_US = 750		//!< adjust when the clock is off by more than this
  };

  //! @param local_time_us	local clock (getTime_usec()) at the measurement
  //! @param TOW_ms		GNSS time of week at the measurement
  //! @param offset_ms		clock offset presently in use
  //! @return			new clock offset: get_TOW() = local ms - offset
  int32_t update( uint64_t local_time_us, int32_t TOW_ms, int32_t offset_ms)
  {
    // the measured offset, computed with the int32 wrap-around of get_TOW()
    int32_t local_ms = (int32_t)( local_time_us / 1000);
    int32_t measured_ms = (int32_t)( (uint32_t)local_ms - (uint32_t)TOW_ms);
    int64_t measured_us = (int64_t)measured_ms * 1000 + (int64_t)( local_time_us % 1000);

    int64_t error_us = measured_us - estimate_us;
    if( ( samples == 0) || ( error_us > STEP_LIMIT_US) || ( error_us < -STEP_LIMIT_US))
      {
	estimate_us = measured_us;
	samples = 1;
	++steps;
	return measured_ms; // as before: the clock set from this measurement
      }

    if( samples < FILTER_LENGTH)
      ++samples;
    estimate_us += error_us / samples;

    // offset_ms is right if the estimate lies within its millisecond
    int64_t deviation_us = estimate_us - ( (int64_t)offset_ms * 1000 + 500);
    if( deviation_us > HYSTERESIS_US)
      return offset_ms + 1;
    if( deviation_us < -HYSTERESIS_US)
      return offset_ms - 1;
    return offset_ms;
  }

  uint32_t get_steps( void) const //!< number of clock steps, for diagnostics
  {
    return steps;
  }

private:
  int64_t estimate_us;	//!< filtered clock offset
  uint32_t samples;	//!< measurements since the last step, up to FILTER_LENGTH
  uint32_t steps;	//!< clock steps since start-up
};

#endif /* TOW_CLOCK_CONTROL_H_ */
