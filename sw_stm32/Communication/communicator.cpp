/***********************************************************************//**
 * @file		communicator.cpp
 * @brief		Main module for data acquisition and signal output
 * @author		Dr. Klaus Schaefer
 * @copyright 		Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * @license 		This project is released under the GNU Public License GPL-3.0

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
#include "main.h"

#include <FreeRTOS_wrapper.h>
#include "navigator.h"
#include "variometer.h"
#include "NMEA_format.h"
#include "common.h"
#include "organizer.h"
#include "CAN_output.h"
#include "CAN_output_task.h"
#include "D_GNSS_driver.h"
#include "GNSS_driver.h"
#include "CAN_distributor.h"
#include "uSD_handler.h"
#include "uSD_helpers.h"
#include "EEPROM_data_file_implementation.h"
#include "communicator.h"
#include "flexible_log_file_implementation.h"
#include "system_support.h"
#include <new>
#include "microphone_driver.h"
#include "mpu_region.h"

COMMON D_GNSS_coordinates_t coordinates;

// The organizer (with navigator and both AHRS filters, ~7.7 KB) is too big
// for the COM task stack: keep it in the MAG_CALC_DATA MPU region (shared with
// the magnetic calibrator only, COMMON is nearly full), constructed in place by
// communicator_runnable(). Not a function-local static: its guard variable
// would end up in .bss, outside the MPU regions of this unprivileged task.
static MAG_CALC_DATA __attribute__((aligned(alignof(organizer_t))))
  uint8_t organizer_memory[sizeof(organizer_t)];
#if SUPPORT_D_GNSS_ACCURACY
COMMON D_GNSS_accuracy_t accuracy;
#endif

COMMON measurement_data_t observations;
COMMON Queue < magnetometer_data_timed_t> external_magnetometer_data_Q( 2,"MAG");
COMMON Queue <imu_data_timed_t> imu_data_Q(2,"IMU");
COMMON Queue <value_and_timestamp_t> static_pressure_Q(2,"P_STAT");
COMMON reminder_flag GNSS_new_data_ready;
COMMON volatile uint32_t GNSS_activity_counter = 0; // ++ by the GNSS task whenever the receiver sends
COMMON Mutex GNSS_data_guard((char *)"GNSS_GRD");

COMMON state_vector_t state_vector;
COMMON float32_t supply_voltage;
COMMON float32_t pitot_pressure;
COMMON float32_t sensor_temperature;

extern "C" void sync_logger (void);

COMMON Semaphore setup_file_handling_completed(1,0,(char *)"SETUP");
COMMON int32_t clock_TOW_offset;
COMMON TOW_clock_control TOW_clock; // used by the GNSS task (unprivileged), zeroed at start-up

COMMON Queue <uint32_t> flight_event_queue(3);
void signal_logger_event( uint32_t event)
{
  flight_event_queue.send( event, 1);
}

#if SUPPORT_D_GNSS_ACCURACY
COMMON GNSS_type GNSS ( coordinates, accuracy);
#else
COMMON GNSS_type GNSS ( coordinates);
#endif

COMMON Queue < communicator_command_t> communicator_command_queue(2,"CMD");

extern RestrictedTask NMEA_task;
extern RestrictedTask communicator_task;

static ROM float year_2000 = 3.12969516e-34f;

void report_horizon_avalability( void)
{
  union{ float f; unsigned u;} horizon;
  horizon.f = configuration (HORIZON);

  if( horizon.u < ( 2000 * 65536 + 256 + 2 )) // default data set in configuration
    {
	update_system_state_clear( HORIZON_NOT_AVAILABLE);
	return;
    }

  if( (coordinates.sat_fix_type & 0x01) == 0) // no GNSS lock -> no date available
    {
	update_system_state_set( HORIZON_NOT_AVAILABLE);
	return;
    }

  unsigned date = (coordinates.year + 2000) * 65536 + coordinates.month * 256 + coordinates.day;

  if( date > horizon.u) // horizon blocking has expired
    {
	update_system_state_clear( HORIZON_NOT_AVAILABLE);
	permanent_data_file.store_data( HORIZON, 1, &year_2000,  true);
    }
  else
	update_system_state_set( HORIZON_NOT_AVAILABLE);
}

static ROM TaskParameters_t usart_3_task_param =
  {
      USART_3_runnable,
      "USART3",
      256,
      0,
      (STANDARD_TASK_PRIORITY+1) | portPRIVILEGE_BIT, // first: start privileged
      0,
    {
      { COMMON_BLOCK, COMMON_SIZE,  portMPU_REGION_READ_WRITE },
      MPU_REGION( USART_3_RX_buffer, portMPU_REGION_READ_ONLY),
      { 0, 0, 0 }
    }
  };

void
communicator_runnable (void*)
{
  imu_data_timed_t imu_data;
  input_data_t new_input;
  value_and_timestamp_t new_data;

  // wait until configuration file read if one is given
  setup_file_handling_completed.wait ();

  report_horizon_avalability();

  organizer_t &organizer = * new( organizer_memory) organizer_t( coordinates, observations);
  organizer.initialize_before_measurement();

  GNSS_configuration_t GNSS_configuration =
      (GNSS_configuration_t) round ( configuration (GNSS_CONFIGURATION));
  update_D_GNSS_baseline( configuration( ANT_BASELENGTH)); // before the GNSS task starts

  switch (GNSS_configuration)
    {
    case GNSS_M9N:
    case GNSS_F9P_F9P:
    case GNSS_X20D:
      {
	TaskParameters_t parameters = usart_3_task_param;
	parameters.pvParameters = (void*) &GNSS_configuration;

	acquire_privileges ();
	RestrictedTask t (parameters);
	drop_privileges();
      }
      break;
    case GNSS_F9P_F9H: // extra task for 2nd GNSS module required
      {
	  {
	    TaskParameters_t parameters = usart_3_task_param;
	    parameters.pvParameters = (void*) &GNSS_configuration;

	    acquire_privileges ();
	    RestrictedTask t (parameters);

	    // still privileged: Task creates privileged tasks, but FreeRTOS V11
	    // strips portPRIVILEGE_BIT if xTaskCreate() is called unprivileged
	    Task usart4_task (USART_4_runnable, "D-GNSS", 256, 0,
			      STANDARD_TASK_PRIORITY + 1);
	    drop_privileges();
	  }
      }
      break;
    default:
      ASSERT( 0);
      break;
    }

  for (int i = 0; i < 100; ++i) // wait 1 s until measurement stable
    {
      (void) imu_data_Q.receive(imu_data, 15);
      while( static_pressure_Q.receive( new_data, 0)) // flush
	  ;
    }

  observations.acc  = imu_data.acc;
  observations.gyro = imu_data.gyro;
  observations.mag  = imu_data.mag;

  GNSS.clear_sat_fix_type ();
  (void)GNSS_new_data_ready.test_and_reset();

  write_configuration_data_now.set(); // initial logging of setup / hw / sw etc.
  // the FILE_FORMAT_VERSION record is written by flex_file.open() into every log file

  // the construction-process may be very slow and shall not wake the watchdog
  // now we can switch to our original priority
  communicator_task.set_priority ( COMMUNICATOR_PRIORITY); // lift priority

  NMEA_task.resume ();
  CAN_task.resume ();

  unsigned synchronizer_10Hz = 10; 	// re-sampling 100Hz -> 10Hz
  unsigned GNSS_watchdog = 0;		// monitor incoming GNSS data rate
  int64_t last_epoch_time_ns = -1;	// GNSS time of the last fresh fix: drop stale duplicates
  bool gnss_stale = false;		// edge-trigger the GNSS_STALE_EPOCH log marker
  uint32_t last_GNSS_activity = GNSS_activity_counter;
  unsigned GNSS_silence = 0;		// 10 ms cycles without a byte from the GNSS receiver
  const unsigned GNSS_SILENCE_LIMIT = 50; // 0.5 s: the GNSS hardware does not respond
  unsigned GNSS_LED_count = 0;		// maintain GNSS LED
  D_GNSS_coordinates_t coordinates_used = D_GNSS_coordinates_t(); // logged GNSS epoch
  GNSS_noise_t GNSS_noise_used = GNSS_noise_t();	// logged as GNSS_ACC: what the AHRS got
#if SUPPORT_D_GNSS_ACCURACY && LOG_D_GNSS_ACCURACY
  D_GNSS_accuracy_t D_GNSS_accuracy_used = D_GNSS_accuracy_t();
#endif
  unsigned old_system_state = 0; 	// trigger on system state changes
  reminder_flag new_GNSS_data_received;

  // this is the MAIN data acquisition and processing loop **********************************************
  while (true)
    {
      // wait for DAQ synchronization from IMU
      bool result = imu_data_Q.receive( imu_data, 15);
      ASSERT( result); // we depend on this timing mechanism !

      // External magnetometer: take every queued sample before the IMU sample is processed,
      // so the 100 Hz update uses the newest one (the organizer keeps the last sample fed).
      // Reading one sample per cycle after the IMU left a sample in the queue and made the
      // organizer use it one cycle later: 20..30 ms old instead of 0..10 ms.
      // MAGNETOMETER_DATA is logged before IMU_DATA so a replay sees the same order.
      {
	magnetometer_data_timed_t external_magnetometer_data;
	while( external_magnetometer_data_Q.receive( external_magnetometer_data, 0))
	  {
	    new_input.type = MAGNETOMETER_DATA;
	    new_input.data = &external_magnetometer_data;
	    organizer.on_new_information( new_input);
	    flex_file.append_record ( MAGNETOMETER_DATA, external_magnetometer_data);
	  }
      }

      new_input.type = IMU_DATA;
      new_input.data = &imu_data;
      organizer.on_new_information( new_input);
      flex_file.append_record ( IMU_DATA, imu_data); // this is used to trigger the 100Hz computations

      observations.acc  = imu_data.acc; // todo fixme IMU data again
      observations.gyro = imu_data.gyro;
      observations.mag  = imu_data.mag;

      while(  static_pressure_Q.receive( new_data, 0))
	{
	  observations.static_pressure = new_data.value; // get newest ...
	  observations.pitot_pressure = pitot_pressure;

	  pressure_data_timed_t pressures;
	  pressures.absolute_pressure = new_data.value;
	  pressures.dynamic_pressure = pitot_pressure;
	  pressures.timestamp = new_data.timestamp;
	  flex_file.append_record ( PRESSURE_DATA, pressures);

	  new_input.type = PRESSURE_DATA;
	  new_input.data = &pressures;
	  organizer.on_new_information( new_input);
	}

      // pick these values from the global variables
      observations.supply_voltage = supply_voltage;
      observations.static_sensor_temperature = sensor_temperature;
      supplementary_data_t supplementary_data;
      supplementary_data.sensor_temperature = sensor_temperature;
      supplementary_data.supply_voltage = supply_voltage;
      flex_file.append_record ( SUPPLEMENTARY_DATA, supplementary_data);

      new_input.type = SUPPLEMENTARY_DATA;
      new_input.data = &supplementary_data;
      organizer.on_new_information( new_input);

      bool fresh_GNSS_epoch = false;
      if ( GNSS_new_data_ready.test_and_reset()) // a buffer arrived from the GNSS receiver
	{
	  bool success = GNSS_data_guard.lock( 2);
	  ASSERT( success);
	  coordinates_used = coordinates; // snapshot under the GNSS lock
	  GNSS_noise_used = GNSS.get_noise();
#if SUPPORT_D_GNSS_ACCURACY && LOG_D_GNSS_ACCURACY
	  D_GNSS_accuracy_used = accuracy;
#endif
	  // Under weak reception the receiver repeats the last epoch. Only an epoch
	  // whose GNSS time advanced counts as fresh; a no-fix epoch always counts
	  // (so the navigator learns the fix was lost). A stale duplicate is dropped
	  // here and lets the GNSS_watchdog below run out -> smooth GNSS-free fallback.
	  int64_t epoch_time_ns =
	      ((((int64_t) coordinates_used.hour * 60 + coordinates_used.minute) * 60
		  + coordinates_used.second) * 1000000000LL) + coordinates_used.nano;
	  if( (coordinates_used.sat_fix_type == SAT_FIX_NONE)
	      || (epoch_time_ns != last_epoch_time_ns))
	    {
	      last_epoch_time_ns = epoch_time_ns;
	      fresh_GNSS_epoch = true;

	      // the organizer takes every GNSS epoch as D_GNSS_DATA (GNSS_DATA is ignored
	      // there), the sensor_data_analyzer replays GNSS_DATA records the same way
	      new_input.type = D_GNSS_DATA;
	      new_input.data = &coordinates;
	      organizer.update_GNSS_noise( GNSS_noise_used);
	      organizer.on_new_information( new_input);
	    }
	  else if( ! gnss_stale) // buffer arrived but the epoch time did not advance
	    {
	      gnss_stale = true;
	      signal_debug_event( GNSS_STALE_EPOCH);
	    }
	  GNSS_data_guard.release();
	}

      if( fresh_GNSS_epoch)
	{
	  gnss_stale = false;
	  new_GNSS_data_received.set();
	  report_horizon_avalability();
	  GNSS_watchdog = 0;
	}
      else
	{
	  if (GNSS_watchdog < 20)
	    ++GNSS_watchdog;
	  else if (GNSS_watchdog == 20) // transition into a GNSS outage: degrade ONCE
	    {
	      ++GNSS_watchdog; // (-> 21) so the no-fix epoch is fed only once per outage
	      // (the GNSS status bits are not touched here: they report the hardware, see below)

	      // Feed a synthetic no-fix epoch to the navigator so it switches smoothly
	      // to the GNSS-free AHRS and the INS-assisted pressure variometer instead
	      // of coasting on the last (now stale) GNSS fix.
	      bool success = GNSS_data_guard.lock( 2);
	      ASSERT( success);
	      coordinates.sat_fix_type = SAT_FIX_NONE;
	      coordinates_used = coordinates;
	      GNSS_noise_used = GNSS.get_noise();
	      new_input.type = D_GNSS_DATA;
	      new_input.data = &coordinates;
	      organizer.on_new_information( new_input);
	      GNSS_data_guard.release();

	      new_GNSS_data_received.set(); // log the no-fix epoch once
	    }
	}

      // GNSS hardware status: GNSS_AVAILABLE / D_GNSS_AVAILABLE say that the receiver
      // responds. They drive the red error LED and the CAN system state. A missing fix,
      // undecodable or repeated epochs must not clear them - only a silent receiver does.
      // (The navigator is degraded independently above, from the epochs themselves.)
      {
	uint32_t GNSS_activity = GNSS_activity_counter;
	if( GNSS_activity != last_GNSS_activity)
	  {
	    last_GNSS_activity = GNSS_activity;
	    GNSS_silence = 0;
	    update_system_state_set (GNSS_AVAILABLE);
	    if (GNSS_configuration > GNSS_M9N)
	      update_system_state_set (D_GNSS_AVAILABLE);
	  }
	else if( GNSS_silence < GNSS_SILENCE_LIMIT)
	  {
	    if( ++GNSS_silence == GNSS_SILENCE_LIMIT) // receiver silent for 0.5 s
	      update_system_state_clear (GNSS_AVAILABLE | D_GNSS_AVAILABLE);
	  }
      }

      // service external commands if any ***************************************************************
      communicator_command_t command;

      if (communicator_command_queue.receive (command, 0))
	{
	 signal_logger_event( CAN_COMMAND_RECEIVED | (command << 8));

	 bool significant_configuration_change;
	 significant_configuration_change = organizer.on_command( command);
	 update_D_GNSS_baseline( configuration( ANT_BASELENGTH)); // may have been changed via CAN

	 if( significant_configuration_change)
	   {
	     report_horizon_avalability ();
	     write_configuration_data_now.set();
	   }
	}

      // get all output information
      organizer.report_data (state_vector);

      // log changes within the sensor status
      if ( system_state != old_system_state)
	    {
	      flex_file.append_record (SENSOR_STATUS, system_state);
	      old_system_state = system_state;
	    }

      // slow 10Hz update and landing detection *********************************************************
      --synchronizer_10Hz;
      if (synchronizer_10Hz == 0)
	{
	  synchronizer_10Hz = 10;
	  trigger_CAN (); // we have new information, deliver it NOW !
	}

      // service the GNSS LED ****************************************************************************
      ++GNSS_LED_count;
      GNSS_LED_count &= 0xff;

      switch (GNSS_configuration)
	{
	case GNSS_F9P_F9H:
	case GNSS_F9P_F9P:
	case GNSS_X20D:
	  switch (coordinates.sat_fix_type & 0x03) // test only the "fix" and "heading" bits here
	    {
	    case SAT_FIX:
	      HAL_GPIO_WritePin (
		  LED_STATUS1_GPIO_Port,
		  LED_STATUS1_Pin,
		  ((GNSS_LED_count & 0xe0) == 0xe0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	      break;
	    case SAT_HEADING | SAT_FIX:
	      HAL_GPIO_WritePin (
		  LED_STATUS1_GPIO_Port,
		  LED_STATUS1_Pin,
		  ((GNSS_LED_count & 0x80) && (GNSS_LED_count & 0x20)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	      break;
	    default:
	      HAL_GPIO_WritePin ( LED_STATUS1_GPIO_Port, LED_STATUS1_Pin, GPIO_PIN_RESET);
	      break;
	    }
	  break;
	case GNSS_M9N:
	  if ( (coordinates.sat_fix_type & 0x03) == SAT_FIX)
	    HAL_GPIO_WritePin (
		LED_STATUS1_GPIO_Port, LED_STATUS1_Pin,
		((GNSS_LED_count & 0xe0) == 0xe0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	  else
	    HAL_GPIO_WritePin ( LED_STATUS1_GPIO_Port, LED_STATUS1_Pin, GPIO_PIN_RESET);
	  break;
	default:
	  ASSERT(false);
	  break;
	}

      // service the red error LED ********************************************************************
      HAL_GPIO_WritePin (
	  LED_ERROR_GPIO_Port,
	  LED_ERROR_Pin,
	  essential_sensors_available (GNSS_configuration > GNSS_M9N) ? GPIO_PIN_RESET : GPIO_PIN_SET);

      // write log file ********************************************************************************
      bool logging = flex_file.is_open ();
      if( logging) // data logging is active
	{
	  bool write_configuration = write_configuration_data_now.test_and_reset();
	  if( write_configuration) // need to write the EEPROM content
	      {
	      // write all valid EEPROM content packed as one flexible file record
		  {
		    // write hardware, firmware id and FLASH SHA256
#define DESCRIPTION_SIZE_BYTES (32+sizeof( uint32_t)*4+32)
		    uint8_t description[DESCRIPTION_SIZE_BYTES];
		    memset( description, 0, 32);
		    strcpy( (char *)description, GIT_TAG_INFO); // fw string
		    extern  uint32_t UNIQUE_ID[4];
		    memcpy( description+32, UNIQUE_ID, sizeof( uint32_t)*4); // hw ID
		    memcpy( description+32+16, firmware_SHA256_digest, 32); // flash program SHA256 digest
		    flex_file.append_record ( LARUS_DESCRIPTION, description);
		  }

		  // write all valid EEPROM content packed as one flexible file record
		  {
#define FLASH_DATA_COPY_SIZE_WORDS 128
		    uint32_t flash_data_copy[FLASH_DATA_COPY_SIZE_WORDS];
		    EEPROM_file_system <LOWEST_UNUSED_EEPROM_ID> flash_data_file(
			(EEPROM_file_system_node *)flash_data_copy, (EEPROM_file_system_node *)flash_data_copy+FLASH_DATA_COPY_SIZE_WORDS);
		    flash_data_file.import_all_data( permanent_data_file, false);
		    flex_file.append_record ( EEPROM_FILE, flash_data_copy, flash_data_file.get_size()/sizeof(uint32_t));
		  }
	      }

	  if ( new_GNSS_data_received.test_and_reset())
	    {
	      // accuracy before the GNSS record: the replay applies it first, as above
	      flex_file.append_record (
		  GNSS_ACC, (uint32_t*) &GNSS_noise_used, sizeof(GNSS_noise_t) / sizeof(uint32_t));

	      switch (coordinates_used.sat_fix_type & 0x03)
		{
		case SAT_FIX:
		default:
		  flex_file.append_record (
		      GNSS_DATA, (uint32_t*) &coordinates_used,  sizeof(GNSS_coordinates_t) / sizeof(uint32_t));
		  break;
		case SAT_FIX | SAT_HEADING:
#if SUPPORT_D_GNSS_ACCURACY && LOG_D_GNSS_ACCURACY
		  flex_file.append_record (
		      D_GNSS_ACC, (uint32_t*) &D_GNSS_accuracy_used, sizeof(D_GNSS_accuracy_t) / sizeof(uint32_t));
#endif
		  flex_file.append_record (
		      D_GNSS_DATA, (uint32_t*) &coordinates_used, sizeof(D_GNSS_coordinates_t) / sizeof(uint32_t));
		  break;
		case SAT_FIX_NONE: // need to log the GNSS status like number of visible satellites etc
		  flex_file.append_record (
		      GNSS_DATA, (uint32_t*) &coordinates_used,   sizeof(GNSS_coordinates_t) / sizeof(uint32_t));
		  break;
		}
	    }

	  { // process event if any
	    struct
	    {
	      uint32_t event;
	      uint32_t time_tow;
	    } event_info;

	    if( flight_event_queue.receive( event_info.event, 0))
	      {
		event_info.time_tow = get_TOW();
		flex_file.append_record ( FLIGHT_EVENT, (uint32_t *)&event_info, sizeof( event_info) / sizeof(uint32_t));
	      }
	  }

	  if( organizer.landing_has_been_detected())
	    perform_after_landing_actions.set();

	} // log file write ****************************************************************************

#if RUN_MICROPHONE
      { // drained also without a log file: old records must not end up in the next one
	microphone_record_t record;
	while( microphone_record_queue.receive( record, 0))
	  if( logging) // not before the header records of a file opened meanwhile
	    flex_file.append_record ( MICROPHONE_DATA, (uint32_t*) &record, sizeof(record) / sizeof(uint32_t));
      }
#endif
    }     // IMU 100Hz loop
}         // task runnable

#define STACKSIZE 2048
static uint32_t __ALIGNED(STACKSIZE*sizeof(uint32_t)) stack_buffer[STACKSIZE];

static ROM TaskParameters_t p =
  { communicator_runnable, "COM",
  STACKSIZE, 0,
  STANDARD_TASK_PRIORITY, stack_buffer,
    {
      { COMMON_BLOCK, COMMON_SIZE,  portMPU_REGION_READ_WRITE },
      { (void *)0x080C0000, 0x00040000, portMPU_REGION_READ_WRITE}, // EEPROM
      { MAG_CALC_DATA_BLOCK, MAG_CALC_DATA_SIZE, portMPU_REGION_READ_WRITE} // organizer + magnetic calibration
    }
  };

COMMON RestrictedTask communicator_task (p);
