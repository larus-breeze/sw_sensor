/** *****************************************************************************
 * @file    	GNSS.cpp
 * @brief   	Data acquisition using a uBlox GNSS receiver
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
#include "GNSS.h"
#include "math.h"
#include <stddef.h>
#include <string.h>
#include "main.h"
#include "common.h"
#include "AHRS.h"
#include "system_state.h"
#include "signal_flight_event.h"
#include "communicator.h"

COMMON uint64_t FAT_time; //!< DOS FAT time for file usage

#define SCALE_MM 0.001f
#define SCALE_MM_NEG -0.001f
#define SCALE_CM 0.01f
#define DEG_2_METER 111111.111e-7f // (10000 / 90) m / degree on great circle
#define ANGLE_SCALE (double)1e-7
#define GNSS_PACKET_DELAY_MS 8

//! Local time (getTime_usec()) of the end of the reception decoded by update(), set by the
//! GNSS driver. From the DMA interrupt, so neither task switching nor a timeout (#351) shifts
//! the clock. 0: not known, take the present time.
COMMON uint64_t GNSS_reception_time_us; // zeroed at start-up, used by the GNSS task (unprivileged)

//! transmission time of a NAV-DAHEADING at 115200 baud, 10 bits per byte
#define DAHEADING_TRANSMISSION_US (( sizeof( uBlox_DAHEADING) + 8) * 10 * 1000000 / 115200)

//! Configured D-GNSS antenna distance |ANT_BASELENGTH| / mm, set by the communicator
//! (the GNSS task can't read the EEPROM file). 0: not known, no length check.
COMMON int32_t D_GNSS_baseline_mm;

//! An X20D heading without a carrier-fixed solution is only accepted if the measured
//! baseline has the configured length: under bad reception the receiver reports
//! "valid" headings with a float or no carrier solution, the baseline then being
//! decimeters to meters off (walk 2026-12-25: 1.5 .. 4.1 m instead of 2 m).
//! A wrong integer ambiguity shifts the length by about one L1 wavelength (19 cm).
//! (F9x: update_delta_F9x() requires a carrier-fixed RELPOSNED anyway.)
#define D_GNSS_BASELINE_TOLERANCE_MM 100
//! NAV-DAHEADING flags, laid out as in NAV-RELPOSNED (tests/gnss_driver/data: 0x6f
//! with float, 0x67 without carrier solution): carrSoln in bits 3..4, 2 = fixed
#define DAHEADING_CARRIER_SOLUTION_MASK  0x18
#define DAHEADING_CARRIER_SOLUTION_FIXED 0x10
#define DAHEADING_HEADING_VALID		 0x40

// Plausibility of the NAV-PVT navigation solution.
// Right after power-on u-blox receivers may report a "3D fix" with gnssFixOK
// from a placeholder solution (D-KCOM 260804: 4 SVs, pDOP 19.8, height 0.0 m).
// Any consumer initializing from it (vertical Kalman filter, density metering)
// starts hundreds of meters off. Accept a solution only if it is really usable.
#define PVT_GNSS_FIX_OK		0x01	//!< fix_flags bit 0: gnssFixOK
#define PVT_INVALID_LLH		0x01	//!< flags3 bit 0 (first byte after pDOP): invalidLlh
#define PVT_MIN_SATELLITES	5	//!< 4 SVs give a solution, but a poor one
#define PVT_MAX_PDOP		1000	//!< 10.0 in 0.01 units (normal operation ~1)
#define PVT_MAX_VACC_MM		20000	//!< 20 m vertical accuracy (normal operation 1..5 m)

// UBX NAV-PVT: pDOP at payload offset 76, flags3 at 78 = reserved[0]
static_assert( offsetof( uBlox_pvt, pDOP) == 76 and offsetof( uBlox_pvt, reserved) == 78,
	       "uBlox_pvt layout does not match UBX NAV-PVT");

static bool PVT_solution_usable( const uBlox_pvt & pvt)
{
  return ( pvt.fix_type == FIX_3d)
      && ( ( pvt.fix_flags & PVT_GNSS_FIX_OK) != 0)
      && ( ( pvt.reserved[0] & PVT_INVALID_LLH) == 0)
      && ( pvt.num_SV >= PVT_MIN_SATELLITES)
      && ( pvt.pDOP <= PVT_MAX_PDOP)
      && ( pvt.vAcc <= PVT_MAX_VACC_MM);
}

#define PVT_VALID_DATE_TIME	0x03	//!< valid bit 0: validDate, bit 1: validTime
#define MS_PER_WEEK		604800000

//! UTC milliseconds since Sunday 00:00 UTC (0 .. MS_PER_WEEK-1), -1 if the date is implausible.
//! The time base for all logged timestamps: it fits into int32_t,
//! the day of the month (formerly used) overflows it after day 24.
static int32_t UTC_time_of_week_ms( const uBlox_pvt & pvt)
{
  if( pvt.year < 2000 || pvt.month < 1 || pvt.month > 12 || pvt.day < 1 || pvt.day > 31
      || pvt.hour < 0 || pvt.hour > 23 || pvt.minute < 0 || pvt.minute > 59
      || pvt.second < 0 || pvt.second > 60)
    return -1;

  // days since 1970-01-01 (proleptic Gregorian calendar, H. Hinnant's days_from_civil)
  int32_t y = (int32_t)pvt.year - ( pvt.month <= 2 ? 1 : 0);
  int32_t era = y / 400;
  int32_t year_of_era = y - era * 400;
  int32_t m = (int32_t)pvt.month;
  int32_t day_of_year = (153 * ( m > 2 ? m - 3 : m + 9) + 2) / 5 + (int32_t)pvt.day - 1;
  int32_t day_of_era = year_of_era * 365 + year_of_era / 4 - year_of_era / 100 + day_of_year;
  int32_t days = era * 146097 + day_of_era - 719468;

  int32_t weekday = (days + 4) % 7; // 1970-01-01 was a Thursday, 0 = Sunday

  int32_t ms = (( weekday * 24 + (int32_t)pvt.hour) * 60 + (int32_t)pvt.minute) * 60 + (int32_t)pvt.second;
  ms = ms * 1000 + pvt.nano / 1000000;
  if( ms < 0) // nano is signed
    ms += MS_PER_WEEK;
  return ms;
}

void GNSS_data_lock( unsigned lock_it)
{
  if( lock_it)
    {
      bool success = GNSS_data_guard.lock(2);
      ASSERT( success);
    }
  else
    GNSS_data_guard.release();
}

#if SUPPORT_D_GNSS_ACCURACY
GNSS_type::GNSS_type( D_GNSS_coordinates_t & coo, D_GNSS_accuracy_t &acc) :
		coordinates( coo),
		noise(),
		accuracy( acc)
	{}
#else
GNSS_type::GNSS_type( D_GNSS_coordinates_t & coo) :
		coordinates( coo),
		noise()
	{}
#endif

#if MEASURE_GNSS_REFRESH_TIME
COMMON float delta_t;
#endif

GNSS_Result GNSS_type::update(const uint8_t * data)
{
	if( *(uint32_t *)data != PVT_PREAMBLE) // misaligned buffer or heading record first
	  return GNSS_ERROR_1; // the GNSS driver logs the leading bytes once per error streak

	if (!checkSumCheck(data + 2, sizeof(uBlox_pvt)))
	  {
	    coordinates.sat_fix_type = 0;
	    return GNSS_ERROR_2;
	  }

	uBlox_pvt pvt;

	uint32_t * from = (uint32_t *)(data + 6);
	uint32_t * to   = (uint32_t *)&pvt;
	unsigned count = sizeof(uBlox_pvt)/sizeof(uint32_t);
	while( count --)
	  *to++ = *from++;

	// tune our timestamp mechanism
	// the timestamp of this data packet has been set in the past.
	// we compare this old timestamp to the present time.
	// GNSS_PACKET_DELAY_MS reflects the estimated propagation time
	// of the data to arrive here.

	/* Pack date and time into a DWORD variable */
	FAT_time = ((pvt.year - 1980) << 25) + (pvt.month << 21) + (pvt.day << 16)
			+ (pvt.hour << 11) + (pvt.minute << 5) + (pvt.second >> 1);

	const bool solution_usable = PVT_solution_usable( pvt);

	GNSS_data_guard.lock();

	coordinates.SATS_number = pvt.num_SV;
	coordinates.pDOP = pvt.pDOP;

	if( not solution_usable)
	  {
	    // invalidate inside the lock: no consumer may ever see the unusable solution as a fix
	    report_dead_GNSS();
	    GNSS_data_guard.release();
	    return GNSS_NO_FIX;
	  }

	coordinates.sat_fix_type |= SAT_FIX;
	coordinates.sat_fix_type &= ~CARRIER_SOLUTION_MASK;
	coordinates.sat_fix_type |= pvt.fix_flags & CARRIER_SOLUTION_MASK; // add the carrier solution bits

	coordinates.latitude = (double) (pvt.latitude) * ANGLE_SCALE;
	coordinates.longitude = (double) (pvt.longitude) * ANGLE_SCALE;
	coordinates.GNSS_MSL_altitude = pvt.height * SCALE_MM;
	coordinates.geo_sep_dm 	= (pvt.height_ellip - pvt.height) * SCALE_CM;

	// record new time
	coordinates.year   = pvt.year % 100;
	coordinates.month  = pvt.month;
	coordinates.day    = pvt.day;
	coordinates.hour   = pvt.hour;
	coordinates.minute = pvt.minute;
	coordinates.second = pvt.second;

	coordinates.nano   = pvt.nano;

	// synchronize the timestamp clock with every PVT epoch (UTC time of week)
	int32_t UTC_TOW = UTC_time_of_week_ms( pvt);
	if( ( ( pvt.valid & PVT_VALID_DATE_TIME) == PVT_VALID_DATE_TIME) && ( UTC_TOW >= 0))
	  set_TOW( ( UTC_TOW + GNSS_PACKET_DELAY_MS) % MS_PER_WEEK,
		   GNSS_reception_time_us != 0 ? GNSS_reception_time_us : getTime_usec());

	coordinates.speed_acc = pvt.sAcc * SCALE_MM;
	noise.hAcc = pvt.hAcc * SCALE_MM;
	noise.vAcc = pvt.vAcc * SCALE_MM;

	coordinates.velocity[NORTH] = pvt.speed[NORTH] * SCALE_MM;
	coordinates.velocity[EAST]  = pvt.speed[EAST]  * SCALE_MM;
	coordinates.velocity[DOWN]  = pvt.speed[DOWN]  * SCALE_MM;

	GNSS_data_guard.release();

	return GNSS_HAVE_FIX;
}

GNSS_Result GNSS_type::update_delta_X20D(const uint8_t * data)
{
	if( *(uint32_t *)data != DAHEADING_PREAMBLE) // heading record not where expected
	  {
	    coordinates.sat_fix_type &= ~SAT_HEADING; // do not keep the previous epoch's heading
	    return GNSS_ERROR_3;
	  }

	if ( not checkSumCheck(data + 2, sizeof(uBlox_DAHEADING)))
	  {
	    coordinates.sat_fix_type &= ~SAT_HEADING;
	    return GNSS_ERROR_4;
	  }

	uBlox_DAHEADING p;
	uint32_t * from = (uint32_t *)(data + 6);
	uint32_t * to   = (uint32_t *)&p;
	unsigned count = sizeof(uBlox_DAHEADING) / sizeof(uint32_t);
	while( count --)
	  *to++ = *from++;

	GNSS_data_guard.lock();

	coordinates.relPosNED[NORTH]= SCALE_MM * (float)(p.relPosN);
	coordinates.relPosNED[EAST] = SCALE_MM * (float)(p.relPosE);
	coordinates.relPosNED[DOWN] = SCALE_MM * (float)(p.relPosD);

#if SUPPORT_D_GNSS_ACCURACY
	accuracy.relPosAccN = SCALE_MM * (float)(p.accN);
	accuracy.relPosAccE = SCALE_MM * (float)(p.accE);
	accuracy.relPosAccD = SCALE_MM * (float)(p.accD);
	accuracy.relPosAccLen = SCALE_MM * (float)(p.acc_len);
	accuracy.relPosHeadingAcc = (float)(p.acc_heading) * 1.745329252e-7f; // 1e-5 deg -> rad
	accuracy.relPosLength = SCALE_MM * (float)(p.relPoslength);
#endif

	// heading plausible: carrier-phase ambiguities resolved or the baseline has the configured length
	const bool carrier_fixed =
	    ( p.flags & DAHEADING_CARRIER_SOLUTION_MASK) == DAHEADING_CARRIER_SOLUTION_FIXED;
	const int32_t baseline_mm = p.relPoslength < 0 ? -p.relPoslength : p.relPoslength;
	const int32_t expected_mm = D_GNSS_baseline_mm;
	const bool baseline_ok = ( expected_mm > 0)
	    && ( baseline_mm - expected_mm <= D_GNSS_BASELINE_TOLERANCE_MM)
	    && ( expected_mm - baseline_mm <= D_GNSS_BASELINE_TOLERANCE_MM);

	// heading only together with a usable position fix:
	// consumers test (sat_fix_type & 0x03) > 0, a heading bit alone would look like a fix
	if( ( p.flags & DAHEADING_HEADING_VALID) and ( coordinates.sat_fix_type & SAT_FIX)
	    and ( carrier_fixed or baseline_ok))
	  {
	    // 1e-5 deg -> rad
	    coordinates.relPosHeading = (float)(p.relPosheading) * 1.745329252e-7f;
	    noise.heading_acc = (float)(p.acc_heading) * 1.745329252e-7f;
	    coordinates.sat_fix_type |= SAT_HEADING;
	  }
	else
	  {
	    coordinates.relPosHeading = 0.0f;
	    noise.heading_acc = 0.0f;
	    coordinates.sat_fix_type &= ~SAT_HEADING;
	  }

	GNSS_data_guard.release();

	return GNSS_HAVE_FIX;
}

GNSS_Result GNSS_type::update_delta_F9x(const uint8_t * data)
{
	if( *(uint32_t *)data != RELPOSNED_PREAMBLE) // heading record not where expected
	  {
	    coordinates.sat_fix_type &= ~SAT_HEADING; // do not keep the previous epoch's heading
	    return GNSS_ERROR_5;
	  }

	if (!checkSumCheck(data + 2, sizeof(uBlox_relpos_NED)))
	  {
	    coordinates.sat_fix_type &= ~SAT_HEADING;
	    return GNSS_ERROR_6;
	  }

	uBlox_relpos_NED p;

	uint32_t * from = (uint32_t *)(data + 6);
	uint32_t * to   = (uint32_t *)&p;
	unsigned count = sizeof(uBlox_relpos_NED)/sizeof(uint32_t);
	while( count --)
	  *to++ = *from++;

	GNSS_data_guard.lock();

	coordinates.relPosNED[NORTH]=0.01f*(float)(p.relPosN) + 0.0001f * (float)(p.relPosHP_N);
	coordinates.relPosNED[EAST] =0.01f*(float)(p.relPosE) + 0.0001f * (float)(p.relPosHP_E);
	coordinates.relPosNED[DOWN] =0.01f*(float)(p.relPosD) + 0.0001f * (float)(p.relPosHP_D);

#if SUPPORT_D_GNSS_ACCURACY
	accuracy.relPosAccN = 0.0001f * (float)(p.accN);
	accuracy.relPosAccE = 0.0001f * (float)(p.accE);
	accuracy.relPosAccD = 0.0001f * (float)(p.accD);
	accuracy.relPosAccLen = 0.0001f * (float)(p.acc_len);
	accuracy.relPosHeadingAcc = (float)(p.acc_heading) * 1.745329252e-7f; // 1e-5 deg -> rad
	accuracy.relPosLength = 0.01f * (float)(p.relPoslength) + 0.0001f * (float)(p.relPosHP_len);
#endif

	// 0x337 on f9pf9h if OK; 0x137 on f9p f9h if OK
	GNSS_Result res = ( (p.flags & 0x1ff) == 0x137) ? GNSS_HAVE_FIX : GNSS_NO_FIX;

	// heading only together with a usable position fix:
	// consumers test (sat_fix_type & 0x03) > 0, a heading bit alone would look like a fix
	if( ( res == GNSS_HAVE_FIX) and ( coordinates.sat_fix_type & SAT_FIX)) // patch
	  {
	    // 1e-5 deg -> rad
	    coordinates.relPosHeading = (float)(p.relPosheading) * 1.745329252e-7f;
	    noise.heading_acc = (float)(p.acc_heading) * 1.745329252e-7f;
	    coordinates.sat_fix_type |= SAT_HEADING;
	  }
	else
	  {
	    coordinates.relPosHeading = 0.0f;
	    noise.heading_acc = 0.0f;
	    coordinates.sat_fix_type &= ~SAT_HEADING;
	  }

	GNSS_data_guard.release();

	return res;
}

GNSS_Result GNSS_type::update_combined ( const uint8_t *data, GNSS_configuration_t gnss)
{
  GNSS_Result res;

  switch( gnss)
  {
    default:
    case GNSS_TYPE_NOT_DEFINED:
      ASSERT( 0);
      break;
    case GNSS_F9P_F9P:
      if( *(uint32_t *)data == RELPOSNED_PREAMBLE) // heading record first
	{
	  res = GNSS.update_delta_F9x( data);
	  if( res >= GNSS_ERROR_1)
	    return res;
	  res = GNSS.update( data + sizeof( uBlox_relpos_NED) + 8);
	}
      else // PVT record first
	{
	  res = GNSS.update( data);
	  if( res >= GNSS_ERROR_1)
	    return res;
	  res = GNSS.update_delta_F9x( data + sizeof( uBlox_pvt) + 8);
	}
      break;
    case GNSS_X20D:
      {
	const bool heading_first = *(uint32_t *)data == DAHEADING_PREAMBLE;
	const uint8_t * heading = heading_first ? data : data + sizeof( uBlox_pvt) + 8;
	const uint8_t * pvt = heading_first ? data + sizeof( uBlox_DAHEADING) + 8 : data;
	uint32_t pvt_iTOW, heading_iTOW;
	memcpy( &pvt_iTOW, pvt + 6, sizeof( pvt_iTOW)); // NAV-PVT payload offset 0
	memcpy( &heading_iTOW, heading + 6 + 4, sizeof( heading_iTOW)); // NAV-DAHEADING payload offset 4

	// Without a valid heading the X20D sends NAV-DAHEADING once per second, about
	// 0.9 s late (#351): never combine the heading of another epoch with this NAV-PVT.
	if( ( *(uint32_t *)pvt == PVT_PREAMBLE) && ( pvt_iTOW != heading_iTOW))
	  {
	    // clear the heading first: no consumer may see this NAV-PVT with the old heading
	    GNSS_data_guard.lock();
	    coordinates.sat_fix_type &= ~SAT_HEADING;
	    GNSS_data_guard.release();
	    // Normally the NAV-DAHEADING follows the NAV-PVT of its epoch. Here an old one came
	    // first and the NAV-PVT is at the end of the buffer: same clock reference as usual.
	    if( heading_first && ( GNSS_reception_time_us != 0))
	      GNSS_reception_time_us += DAHEADING_TRANSMISSION_US;
	    return GNSS.update( pvt);
	  }

	if( heading_first)
	  {
	    res = GNSS.update_delta_X20D( data);
	    if( res >= GNSS_ERROR_1)
	      return res;
	    res = GNSS.update( pvt);
	  }
	else
	  {
	    res = GNSS.update( data);
	    if( res >= GNSS_ERROR_1)
	      return res;
	    res = GNSS.update_delta_X20D( heading);
	  }
      }
  }

  return res;
}

//! no usable solution: clear fix, heading and carrier bits, altitude, velocity and accuracies.
//! Call with GNSS_data_guard locked. The GNSS task signals GNSS_new_data_ready after every update.
void GNSS_type::report_dead_GNSS (void)
{
  coordinates.velocity[NORTH] 	= ZERO;
  coordinates.velocity[EAST]	= ZERO;
  coordinates.velocity[DOWN]	= ZERO;
  coordinates.GNSS_MSL_altitude	= ZERO;
  coordinates.speed_acc 	= ZERO;
  coordinates.sat_fix_type	= SAT_FIX_NONE;
  noise.hAcc = noise.vAcc = noise.heading_acc = ZERO;
}
