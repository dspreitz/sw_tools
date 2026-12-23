/***********************************************************************//**
 * @file		sensor_data_analyzer.cpp
 * @brief		PC-based Software-In-The-Loop Data Analyzer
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

#ifdef _WIN32
# include "windows.h"
#else
# include <unistd.h>
#endif

#include <system_configuration.h>

#include <iostream>
#include <fstream>
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "time.h"
#include "math.h"
#include "persistent_data_file_emulation.h"
#include "data_structures.h"
#include "persistent_data.h"
#include "EEPROM_emulation.h"
#include "organizer.h"
#include <fenv.h>
#include "system_state.h"
#include "magnetic_induction_report.h"
#include "ascii_support.h"
#include "abstract_EEPROM_storage.h"
#include "flexible_log_file_implementation.h"
#include "persistent_data.h"
#include "compass_calibrator_3D.h"
#include "mutex_implementation.h"
#include "takeoff_finder.h"
#include "pitot_offset_finder.h"
#if EXPORT_PARQUET_FILE
# include "parquet_export.h"
# include "utc_time_of_week.h"
# include <string>
#endif

void print_flight_event_info( uint32_t data, unsigned time);

#define MAX_SUPPORTED_RECORD_SIZE_WORDS 256
#define VARIOMETER_SIGNALS 11 // Parquet columns appended after state_vector_t, see parquet_export.h
#define PRINT_GNSS_RATE 0
#define HONORIZE_EXTERNAL_INDUCTION 1
uint32_t buffer[128];
flexible_log_file_implementation_t flex_file (buffer, 128);

bool
write_block (uint32_t *p_data, uint32_t size_words)
{
  return flex_file.write_block (p_data, size_words);
}

void
signal_logger_event (uint32_t event)
{

}

Mutex_Wrapper_Type my_mutex;

magnetic_calculation_data_t temporary_mag_calculation_data;

compass_calibrator_3D_t compass_calibrator_3D (temporary_mag_calculation_data);
compass_calibrator_3D_t external_compass_calibrator_3D (
    temporary_mag_calculation_data);

// time of the previous output sample, as in the parquet time_ms column (UTC time of week, -1
// before the first GNSS time): report when a calibration was computed. Old logs have no IMU timestamps.
int32_t last_report_time_ms = -1;

//! the firmware runs this in its MAG_CALC task and logs (EXT_)MAG_CALIBRATION_DONE;
//! here: compute synchronously and report result and parameters (offset / gain per axis)
void
trigger_compass_calibrator_3D_calculation (bool calculate_external_magnetometer)
{
  compass_calibrator_3D_t &calibrator =
      calculate_external_magnetometer ? external_compass_calibrator_3D : compass_calibrator_3D;
  bool success = calibrator.calculate ();
  printf ("@ %d ms: %s magnetometer calibration %s", last_report_time_ms,
	  calculate_external_magnetometer ? "EXTERNAL" : "internal", success ? "computed" : "FAILED");
  const computation_float_type *c = calibrator.get_current_parameters ();
  if (success && c)
    for (unsigned axis = 0; axis < 3; ++axis) // c[axis][0] = offset, c[axis][1..3] = matrix row
      printf ("  %c: off %.2f gain %.3f", "xyz"[axis], (double) c[4 * axis], (double) c[4 * axis + 1 + axis]);
  printf ("\n");
  if (success && c) // full transfer: body[axis] = c0 + c1 * raw_x + c2 * raw_y + c3 * raw_z
    for (unsigned axis = 0; axis < 3; ++axis)
      printf ("    row %c: %+.4f %+.5f %+.5f %+.5f\n", "xyz"[axis], (double) c[4 * axis],
	      (double) c[4 * axis + 1], (double) c[4 * axis + 2], (double) c[4 * axis + 3]);
}

#ifdef _WIN32
# pragma float_control(except, on)
#endif

using namespace std;

uint32_t system_state;
state_vector_t state_vector;
D_GNSS_coordinates_t coordinates;
measurement_data_t observations;
supplementary_data_t supplementary_data;

uint32_t fake_system_state // fake system state here in lack of hardware
= GNSS_AVAILABLE | MTI_SENSOR_AVAILABE | MS5611_STATIC_AVAILABLE
    | PITOT_SENSOR_AVAILABLE;

uint32_t UNIQUE_ID[4] =
  { 0x4711, 0, 0, 0 };

//! optional sensor orientation override from the command line: -r=roll -p=pitch -y=yaw / degrees
struct orientation_override_t
{
  bool active[3] = { false, false, false };
  float degrees[3] = { 0.0f, 0.0f, 0.0f };
} orientation_override;

//! optional static pressure error override: -s=c,lag (lag / s)
struct static_error_override_t
{
  bool active = false;
  float value[2] = { 0.0f, 0.0f };
} static_error_override;

//! simulated GNSS outages, option -g=start,duration[,period] (seconds after the takeoff):
//! the GNSS records are dropped, the first one of each outage is fed as a no-fix epoch,
//! as the firmware's GNSS watchdog does when the receiver stops delivering fresh epochs
static struct
{
  bool active = false;
  double start_s = 0.0, duration_s = 0.0, period_s = 0.0;
  unsigned reference_sample = 0; //!< takeoff sample, 0 if no takeoff found
  bool in_outage = false;
  unsigned outages = 0;
} GNSS_outage_simulation;

static bool
simulated_GNSS_outage (unsigned sample_index)
{
  const auto &g = GNSS_outage_simulation;
  if (not g.active or sample_index < g.reference_sample)
    return false;
  double t = (sample_index - g.reference_sample) * 0.01 - g.start_s;
  if (t < 0.0)
    return false;
  if (g.period_s > 0.0)
    t = fmod (t, g.period_s);
  return t < g.duration_s;
}

//! sat_fix_type of the GNSS record just read, see feed_GNSS_epoch()
static uint8_t sat_fix_type_logged = 0;

//! decide if the GNSS record just read into "coordinates" goes to the organizer
//! (simulated outages: dropped, the first one of each outage as a no-fix epoch)
static bool
feed_GNSS_epoch (unsigned sample_index)
{
  auto &g = GNSS_outage_simulation;
  sat_fix_type_logged = coordinates.sat_fix_type;
  if (not simulated_GNSS_outage (sample_index))
    {
      g.in_outage = false;
      return true;
    }
  if (g.in_outage)
    return false;
  g.in_outage = true;
  ++g.outages;
  coordinates.sat_fix_type = SAT_FIX_NONE;
  return true;
}

//! remove "-r=", "-p=", "-y=", "-s=", "-g=" options from argv, return false on a malformed option
static bool
parse_orientation_options (int &argc, char *argv[])
{
  const char option[3] = { 'r', 'p', 'y' };
  int out = 1;
  for (int in = 1; in < argc; ++in)
    {
      const char *a = argv[in];
      bool is_option = false;
      for (unsigned i = 0; i < 3; ++i)
	if (a[0] == '-' and a[1] == option[i] and a[2] == '=')
	  {
	    char *end;
	    orientation_override.degrees[i] = strtof (a + 3, &end);
	    if (end == a + 3 or *end != 0)
	      return false;
	    orientation_override.active[i] = true;
	    is_option = true;
	  }
      if (a[0] == '-' and a[1] == 's' and a[2] == '=')
	{
	  char *end;
	  static_error_override.value[0] = strtof (a + 3, &end);
	  if (*end != ',')
	    return false;
	  const char *lag = end + 1;
	  static_error_override.value[1] = strtof (lag, &end);
	  if (end == lag or *end != 0)
	    return false;
	  static_error_override.active = true;
	  is_option = true;
	}
      if (a[0] == '-' and a[1] == 'g' and a[2] == '=')
	{
	  auto &g = GNSS_outage_simulation;
	  char *end;
	  g.start_s = strtod (a + 3, &end);
	  if (*end != ',')
	    return false;
	  const char *duration = end + 1;
	  g.duration_s = strtod (duration, &end);
	  if (end == duration or g.duration_s <= 0.0)
	    return false;
	  if (*end == ',')
	    {
	      const char *period = end + 1;
	      g.period_s = strtod (period, &end);
	      if (end == period or g.period_s <= g.duration_s)
		return false;
	    }
	  if (*end != 0)
	    return false;
	  g.active = true;
	  is_option = true;
	}
      if (not is_option)
	argv[out++] = argv[in];
    }
  argc = out;
  return true;
}

//! pitot offset measured before takeoff (find_pitot_offset), used if constant
pitot_offset_result_t pitot_offset_override;

//! store a configuration value (float, SI units / radians) into the permanent data file:
//! configuration() reads from there and configuration.lrsx / config.EEPROM are written from there.
//! (write_EEPROM_value() is a no-op stub in the analyzer.) @return true on error
static bool
store_configuration_value (EEPROM_PARAMETER_ID id, float value)
{
  if (permanent_data_file.store_data (id, 1, &value) == 0)
    return true;
  float check;
  return read_EEPROM_value (id, check) or (check != value);
}

//! overwrite sensor orientation and pitot offset in the permanent data file,
//! call before organizer->initialize_before_measurement()
static void
apply_configuration_override (void)
{
  const EEPROM_PARAMETER_ID id[3] = { SENS_TILT_ROLL, SENS_TILT_PITCH, SENS_TILT_YAW };
  const char *name[3] = { "roll", "pitch", "yaw" };
  for (unsigned i = 0; i < 3; ++i)
    if (orientation_override.active[i])
      {
	if (store_configuration_value (id[i], orientation_override.degrees[i] * M_PI_F / 180.0f))
	  printf ("Sensor orientation override: writing %s failed\n", name[i]);
	else
	  printf ("Sensor orientation override: %s = %.3f deg\n", name[i], orientation_override.degrees[i]);
      }

  if (pitot_offset_override.constant)
    {
      float EEPROM_offset = 0.0f;
      (void) read_EEPROM_value (PITOT_OFFSET, EEPROM_offset);
      // the sensor's EEPROM holds whole Pa only: round here
      if (store_configuration_value (PITOT_OFFSET, roundf (pitot_offset_override.mean)))
	printf ("Pitot offset override: writing failed\n");
      else
	printf ("Pitot offset override: %.0f Pa (measured %.2f Pa, EEPROM had %.0f Pa)\n",
		roundf (pitot_offset_override.mean), pitot_offset_override.mean, EEPROM_offset);
    }

  if (static_error_override.active)
    {
      if (permanent_data_file.store_data (STATIC_PRESSURE_ERROR, 2, static_error_override.value) == 0)
	printf ("Static pressure error override: writing failed\n");
      else
	printf ("Static pressure error override: c = %+.4f, lag = %.3f s\n",
		static_error_override.value[0], static_error_override.value[1]);
    }
}

int
main (int argc, char *argv[])
{
  organizer_t *organizer=0;

#ifndef _WIN32
  // avoid using FE_UNDERFLOW as it may occur occasionally when filters decay
  feenableexcept ( FE_DIVBYZERO | FE_INVALID | FE_OVERFLOW);
#endif

  if ((not parse_orientation_options (argc, argv)) or ((argc != 2) and (argc != 3)))
    {
      printf ("usage: %s [-r=roll] [-p=pitch] [-y=yaw] [-s=c,lag] [-g=start,duration[,period]] infile.lrsx [configuration.lrsx]\n"
	      "  -r -p -y: sensor orientation / degrees, overrides the EEPROM data\n"
	      "  -s: static pressure error coefficient and lag / s, overrides the EEPROM data\n"
	      "  -g: simulated GNSS outage(s) / s after the takeoff, repeated every period if given\n"
	      "  the pitot offset is measured before takeoff and overrides the EEPROM data if constant\n", argv[0]);
      return -1;
    }

  // pre-processing: find the takeoff, skip the output before takeoff - OUTPUT_START_BEFORE_TAKEOFF_S,
  // measure the pitot offset before takeoff
  unsigned output_start_sample = 0;
  unsigned sample_index = 0; // BASIC_SENSOR_DATA / IMU_DATA records, counted as in find_takeoff_sample
    {
      unsigned takeoff_sample;
      if (find_takeoff_sample (argv[1], takeoff_sample))
	{
#if OUTPUT_START_BEFORE_TAKEOFF_S > 0
	  const unsigned SAMPLES_BEFORE_TAKEOFF = OUTPUT_START_BEFORE_TAKEOFF_S * 100; // 100 Hz
	  output_start_sample = takeoff_sample > SAMPLES_BEFORE_TAKEOFF ? takeoff_sample - SAMPLES_BEFORE_TAKEOFF : 0;
#endif
	  GNSS_outage_simulation.reference_sample = takeoff_sample;
	  printf ("Takeoff at sample %u (%.1f min), output starts at sample %u (%.1f min)\n",
		  takeoff_sample, takeoff_sample / 6000.0, output_start_sample, output_start_sample / 6000.0);

	  pitot_offset_result_t &p = pitot_offset_override;
	  if (find_pitot_offset (argv[1], takeoff_sample, p))
	    printf ("Pitot before takeoff: %u samples, mean %.2f Pa, stddev %.2f Pa, half difference %+.2f Pa -> %s\n",
		    p.samples, p.mean, p.stddev, p.half_difference, p.constant ? "constant, used as offset" : "not constant, EEPROM offset kept");
	  else
	    printf ("Pitot before takeoff: no standstill data, EEPROM offset kept\n");
	}
      else
	printf ("No takeoff found, all samples are written, EEPROM pitot offset kept\n");
    }

  if (GNSS_outage_simulation.active)
    {
      const auto &g = GNSS_outage_simulation;
      printf ("Simulated GNSS outage: %.1f s from %.1f s after sample %u", g.duration_s, g.start_s, g.reference_sample);
      if (g.period_s > 0.0)
	printf (", repeated every %.1f s", g.period_s);
      printf ("\n");
    }

  bool start_with_given_configuration = false;
  if (argc == 3)
    {
	  read_permanent_data_file (argv[2]);
	  start_with_given_configuration = true;
	    if( organizer == 0)
	      organizer = new organizer_t( coordinates, observations);
	  apply_configuration_override ();
	  organizer->initialize_before_measurement ();
    }
  else
    {
      // initialize empty EEPROM data file
      memset ((uint8_t*) permanent_data_file_storage, 0xff,
      EEPROM_FILE_SYSTEM_SIZE * sizeof(uint32_t));
      permanent_data_file.set_memory_to_existing_data (
	  (uint32_t*) permanent_data_file_storage,
	  (uint32_t*) permanent_data_file_storage + EEPROM_FILE_SYSTEM_SIZE);
      start_with_given_configuration = false;
    }

  ifstream in_file (argv[1], ios::in | ios::binary | ios::ate);
  if (not in_file.is_open ())
    {
      cout << "Unable to open file";
      return -1;
    }

  in_file.seekg (0, ios::beg);

  uint32_t *input_buffer = new uint32_t[MAX_SUPPORTED_RECORD_SIZE_WORDS];
  unsigned records = 0;

  bool success;
  unsigned records_out = 0;
  unsigned x_mag_records = 0;
  unsigned GNSS_accuracy_records = 0;
  unsigned D_GNSS_accuracy_records = 0;
  unsigned GNSS_sample_number = 0;
  system_state = fake_system_state;
  magnetometer_data_timed_t external_induction_timed;

#if EXPORT_PARQUET_FILE
  parquet_export_t parquet_file;
  if (not parquet_file.open ((std::string (argv[1]) + ".parquet").c_str ()))
    cout << "Parquet export disabled\n";
  else
    {
      // the schema must match the record packed below, field by field
      const size_t record_bytes = sizeof(observations) + sizeof(float3vector)
	  + offsetof(D_GNSS_coordinates_t, relPosHeading) + sizeof(float) + sizeof(system_state)
	  + sizeof(state_vector_t) + VARIOMETER_SIGNALS * sizeof(float) + sizeof(int32_t);
      if (parquet_file.record_size () != record_bytes)
	{
	  cout << "Parquet schema (" << parquet_file.record_size () << " bytes) does not match the record ("
	      << record_bytes << " bytes): Parquet export disabled\n";
	  parquet_file.close ();
	}
    }

  // time_ms column: UTC time of week, see utc_time_of_week.h
  utc_time_of_week_t utc_time_of_week;
  int64_t basic_sample_clock_ms = 0; // sample clock of the old log format: 10 ms per sample

  // One Parquet row per output sample, column layout see parquet_export.h
  auto export_parquet_record = [&] (int32_t time_ms)
    {
      if (not parquet_file.is_open ())
	return;

      uint32_t record[(sizeof(measurement_data_t) + sizeof(float3vector)
	  + sizeof(D_GNSS_coordinates_t) + sizeof(uint32_t)
	  + sizeof(state_vector_t) + VARIOMETER_SIGNALS * sizeof(float) + sizeof(int32_t))
	  / sizeof(uint32_t)];
      uint8_t *p = (uint8_t*) record;

      memcpy (p, &observations, sizeof(observations));
      p += sizeof(observations);
      memcpy (p, &(external_induction_timed.induction), sizeof(float3vector));
      p += sizeof(float3vector);
      // copy the GNSS coordinates without the trailing struct padding
      constexpr size_t coordinates_size = offsetof(D_GNSS_coordinates_t, relPosHeading) + sizeof(float);
      memcpy (p, &coordinates, coordinates_size);
      p += coordinates_size;
      memcpy (p, &system_state, sizeof(system_state));
      p += sizeof(system_state);
      memcpy (p, &state_vector, sizeof(state_vector_t));
      p += sizeof(state_vector_t);
      const navigator_t &navigator = organizer->get_navigator ();
      const variometer_t &variometer = navigator.get_variometer ();
      const netto_vario_t &netto = navigator.get_netto_vario ();
      const float variometer_signals[VARIOMETER_SIGNALS] =
	{ variometer.get_speed_compensation (3),
	    variometer.get_vario_uncompensated_ins (), navigator.get_speed_compensator_wind ()[DOWN],
	    netto.get_netto_raw (), netto.get_netto_reference (), netto.get_alpha_eff (),
	    variometer.get_vario_pressure_unfiltered (),
	    navigator.get_pressure_vario ().get_vario (), navigator.get_pressure_vario ().get_vario_unfiltered (),
	    variometer.get_vertical_acceleration_correction (),
	    variometer.get_filtered_GNSS_altitude () // GNSS MSL altitude + INS vertical acceleration, up positive
	};
      memcpy (p, variometer_signals, sizeof(variometer_signals));
      p += sizeof(variometer_signals);
      memcpy (p, &time_ms, sizeof(time_ms));
      p += sizeof(time_ms);
      parquet_file.append (record, p - (uint8_t*) record);
    };
#endif

  record_header_t record_header;
  unsigned data_size_words;
  unsigned LRSX_file_format_version = 1; // start with default value
  bool any_record_accepted = false; // for the format detection without FILE_FORMAT_VERSION record
  bool in_zero_size_run = false; // report a run of zero-size headers once
  input_data_t new_input;
  int timestamp_TOW = 0; // fake timestamp in lack of a real one

#if PRINT_GNSS_RATE
  int old = 0;
  int delta = 0;
  int old_delta = 0;
#endif

  ensure_EEPROM_parameter_integrity ();

  while (in_file.read ((char*) input_buffer, sizeof(record_header_t)))
    {
      uint32_t *data_start;

      // read the record header
      unsigned bytes_read = in_file.gcount ();
      if (bytes_read != sizeof(record_header_t))
	break; // EOF ?

      record_header = *(record_header_t*) input_buffer;

      // A zero size cannot be skipped by its own length: (0 - 1) words below would read the rest
      // of the file into input_buffer (heap overflow, e.g. zero padding after a new session's
      // header records). Step over these 4 bytes and resynchronize, reported once per zero run.
      if (record_header.total_size == 0)
	{
	  if (not in_zero_size_run)
	    printf ("\nZERO-SIZE RECORD HEADER after record # %d: skipping to the next record\n", records);
	  in_zero_size_run = true;
	  continue;
	}
      in_zero_size_run = false;

      data_start = input_buffer + 1;

      // read the record data
      unsigned data_size_bytes = (record_header.total_size - 1)
	  * sizeof(uint32_t);
      in_file.read ((char*) data_start, data_size_bytes);
      if (in_file.gcount () != data_size_bytes)
	break; // EOF ?

      // verify the record's integrity
      data_size_words = flexible_log_file_t::verify_record_get_size (
	  input_buffer, LRSX_file_format_version);

      // the sensor writes the format-switch record already in the new format
      if ((data_size_words == 0) and (record_header.record_type == FILE_FORMAT_VERSION))
	data_size_words = flexible_log_file_t::verify_record_get_size (
	    input_buffer, flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION);

      // log files opened after a landing (firmware up to 0.8.1-147) lack the FILE_FORMAT_VERSION
      // record: if the first records are no V1 records, try the present format
      if ((data_size_words == 0) and (not any_record_accepted)
	  and (LRSX_file_format_version != flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION))
	{
	  data_size_words = flexible_log_file_t::verify_record_get_size (
	      input_buffer, flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION);
	  if (data_size_words != 0)
	    {
	      LRSX_file_format_version = flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION;
	      printf ("No FILE_FORMAT_VERSION record: format version %u detected\n",
		      LRSX_file_format_version);
	    }
	}
      if (data_size_words != 0)
	any_record_accepted = true;

      if (data_size_words == 0) // error, format not recognized
	{
	  printf ("\nBAD RECORD # %d, WRONG CRC, NODE=%08x \n", records,
		  input_buffer[0]);
	  continue;
	}

      switch (record_header.record_type)
	{
	case FILE_FORMAT_VERSION:
	  {
	    if( data_size_words == 1)
	      LRSX_file_format_version = input_buffer[1];
	  }
	  break;
// ***********************************************************************************************************
	case FLIGHT_EVENT:
	  {
	    switch (data_size_words)
	      {
	      case 1:
		print_flight_event_info (input_buffer[1], records);
		break;
	      case 2:
		print_flight_event_info (input_buffer[1], input_buffer[2]); // event, timestamp
		break;
	      default:
		printf ("\nBAD RECORD # %d, NODE=%08x \n", records, input_buffer[0]);
		break;
	      }
	    if( (organizer != 0) and ( (event)( input_buffer[1] & 0xff) == CAN_COMMAND_RECEIVED))
	      {
	      // feed any command to the organizer and report it's response
	      bool result = organizer->on_command( (communicator_command_t)((input_buffer[1] & 0xff00) >> 8));
		printf ("SIM CMD Response: %s\n", result ? "true" : "false");
	      }
	  }
	  break;
// ***********************************************************************************************************
	case EEPROM_FILE:
	  {
	    if (start_with_given_configuration) // ignore this record
	      break;

	    {
		    memset ((uint8_t*) permanent_data_file_storage, 0xff,
		    EEPROM_FILE_SYSTEM_SIZE * sizeof(uint32_t));
		    memcpy (permanent_data_file_storage, (uint8_t*) (input_buffer + 1),
			    data_size_words * sizeof(uint32_t));
		    permanent_data_file.set_free_space ();
		    permanent_data_file.setup_registry ();
		    success = permanent_data_file.is_consistent ();
		    if (not success)
		      {
			cout << "EEPROM data entry not consistent\n";
			return -1;
		      }

		    cout << "EEPROM data read:\n";
		    permanent_data_file.dump_all_entries ();
	      }

	    if( organizer == 0)
	      organizer = new organizer_t( coordinates, observations);

	    apply_configuration_override ();
	    organizer->initialize_before_measurement ();

	  }
	  break;
// ***********************************************************************************************************
	case EEPROM_FILE_RECORD:
	  {
	    if (start_with_given_configuration)
	      break;

	    EEPROM_file_system_node *candidate =
		(EEPROM_file_system_node*) data_start;
	    if (not EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID>::node_is_consistent (
		candidate))
	      {
		printf (" EEPROM data file (id = %d sz= %d) not consistent\n",
			candidate->id, candidate->size);
		return -1;
	      }
	    EEPROM_file_system_node::ID_t id = candidate->id;

	    permanent_data_file.store_data (id, candidate->size - 1,
					    (void*) (candidate + 1));
	    printf ("id= %d val = %e\n", id, *(float*) (candidate + 1));

	    if (id == 43)
	      {
		success = permanent_data_file.is_consistent ();

		if (not success)
		  {
		    cout << "EEPROM data entry not consistent\n";
		    return -1;
		  }

		if( organizer == 0)
		  organizer = new organizer_t( coordinates, observations);

		apply_configuration_override ();
		organizer->initialize_before_measurement ();
	      }

	  }
	  break;
// ***********************************************************************************************************
	case LARUS_DESCRIPTION:
	  {
	    printf ("\nFirmware: %s\n", (char*) (input_buffer + 1));
	    printf ("Larus ID:\n%08x%08x%08x%08x\n", input_buffer[9],
		    input_buffer[10], input_buffer[11], input_buffer[12]);
	    // the digest is a byte array: print it byte by byte as the firmware's *.EEPROM file does
	    // (as uint32_t words it came out byte-swapped per word on little-endian machines)
	    const uint8_t *sha = (const uint8_t*) (input_buffer + 13);
	    printf ("Flash SHA256:\n");
	    for (unsigned i = 0; i < 32; ++i)
	      printf ((i % 16) == 15 ? "%02x\n" : "%02x", sha[i]);
	    printf ("\n");
	  }
	  break;
// ***********************************************************************************************************
	case BASIC_SENSOR_DATA:
	  {
	    const bool write_output = sample_index++ >= output_start_sample;
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    if (data_size_words * sizeof(uint32_t) == sizeof(observations))
	      memcpy ((uint8_t*) &observations, (uint8_t*) data_start,
		      data_size_words * sizeof(uint32_t));
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    // simulate LRSX V2.0 measurements taking the observations data
	    imu_data_timed_t imu_data;

	    imu_data.acc = observations.acc;
	    imu_data.mag = observations.mag;
	    imu_data.gyro = observations.gyro;
	    imu_data.timestamp = timestamp_TOW;
	    new_input.type = IMU_DATA;
	    new_input.data = &imu_data;
	    organizer->on_new_information (new_input);

	    pressure_data_timed_t pressure_record;
	    pressure_record.absolute_pressure = observations.static_pressure;
	    pressure_record.dynamic_pressure = observations.pitot_pressure;
	    pressure_record.timestamp = timestamp_TOW;
	    new_input.type = PRESSURE_DATA;
	    new_input.data = &pressure_record;
	    organizer->on_new_information (new_input);

	    supplementary_data_t supp_data;
	    supp_data.sensor_temperature = observations.static_sensor_temperature;
	    supp_data.supply_voltage = observations.supply_voltage;
	    new_input.type = SUPPLEMENTARY_DATA;
	    new_input.data = &supp_data;
	    organizer->on_new_information (new_input);

	    timestamp_TOW += 10; // ms
	    ++records;

#if EXPORT_PARQUET_FILE
	    const int32_t time_ms = utc_time_of_week.on_sample (basic_sample_clock_ms); // keep the clock running
	    basic_sample_clock_ms += 10;
	    last_report_time_ms = time_ms;
#endif
	    if (not write_output)
	      break;

	    organizer->report_data (state_vector);
#if EXPORT_PARQUET_FILE
	    export_parquet_record (time_ms);
#endif
	    ++records_out;
	  }
	  break;
// ***********************************************************************************************************
	case IMU_DATA:
	  {
	    const bool write_output = sample_index++ >= output_start_sample;
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    imu_data_timed_t imu_data;

	    if (data_size_words * sizeof(uint32_t) == sizeof(imu_data))
	      memcpy ((uint8_t*) &imu_data, (uint8_t*) data_start,
		      data_size_words * sizeof(uint32_t));
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    observations.acc = imu_data.acc;
	    observations.mag = imu_data.mag;
	    observations.gyro = imu_data.gyro;
	    timestamp_TOW = imu_data.timestamp;

	    new_input.type = IMU_DATA;
	    new_input.data = &imu_data;
	    organizer->on_new_information (new_input);

	    ++records;

#if EXPORT_PARQUET_FILE
	    const int32_t time_ms = utc_time_of_week.on_sample (imu_data.timestamp); // keep the clock running
	    last_report_time_ms = time_ms;
#endif
	    if (not write_output)
	      break;

	    organizer->report_data ( state_vector);
#if EXPORT_PARQUET_FILE
	    export_parquet_record (time_ms);
#endif
	    ++records_out;
	  }
	  break;
// ***********************************************************************************************************
	case SUPPLEMENTARY_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    supplementary_data_t supp_data;
	    if (data_size_words * sizeof(uint32_t)
		== sizeof(supplementary_data_t))
	      memcpy ((uint8_t*) &supp_data, (uint8_t*) data_start,
		      data_size_words * sizeof(uint32_t));
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    observations.supply_voltage = supp_data.supply_voltage;
	    observations.static_sensor_temperature =
		supp_data.sensor_temperature;

	    new_input.type = SUPPLEMENTARY_DATA;
	    new_input.data = &supp_data;
	    organizer->on_new_information (new_input);

	  }
	  break;
// ***********************************************************************************************************
	case PRESSURE_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    pressure_data_timed_t pressure_record;

	    if (data_size_words * sizeof(uint32_t)
		== sizeof(pressure_data_timed_t))
	      memcpy ((uint8_t*) &pressure_record, (uint8_t*) data_start,
		      data_size_words * sizeof(uint32_t));
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    new_input.type = PRESSURE_DATA;
	    new_input.data = &pressure_record;
	    organizer->on_new_information (new_input);

	    observations.static_pressure = pressure_record.absolute_pressure;
	    observations.pitot_pressure = pressure_record.dynamic_pressure;

	  }
	  break;
// ***********************************************************************************************************
	case MAGNETOMETER_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

#if HONORIZE_EXTERNAL_INDUCTION
	    if (data_size_words * sizeof(uint32_t) == sizeof(float3vector))
	      {
		// no timestamp (older data)
		memcpy ((uint8_t*) &(external_induction_timed), (uint8_t*) data_start, sizeof(float3vector));
		external_induction_timed.timestamp = timestamp_TOW;
	      }
	    else if(	(data_size_words * sizeof(uint32_t) == sizeof(external_induction_timed)))
	      {
		  memcpy ((uint8_t*) &(external_induction_timed), (uint8_t*) data_start, sizeof(external_induction_timed));
	      }
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    new_input.type = MAGNETOMETER_DATA;
	    new_input.data = &external_induction_timed;
	    organizer->on_new_information (new_input);

	    ++x_mag_records;

	    system_state |= EXTERNAL_MAGNETOMETER_AVAILABLE;
#else
	system_state &= ~EXTERNAL_MAGNETOMETER_AVAILABLE;
#endif
	  }
	  break;
// ***********************************************************************************************************
	case D_GNSS_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    if (data_size_words * sizeof(uint32_t) != sizeof(D_GNSS_coordinates_t))
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    memcpy ((uint8_t*) &(coordinates), (uint8_t*) (input_buffer + 1),
		    data_size_words * sizeof(uint32_t));

	    if (feed_GNSS_epoch (sample_index))
	      {
		new_input.type = D_GNSS_DATA;
		new_input.data = &coordinates;
		organizer->on_new_information (new_input);
		coordinates.sat_fix_type = sat_fix_type_logged; // restored after a simulated no-fix epoch
	      }
#if EXPORT_PARQUET_FILE
	    utc_time_of_week.on_GNSS (coordinates);
#endif

	    timestamp_TOW =
		coordinates.day * 24
		+ coordinates.hour;
	    timestamp_TOW =
		timestamp_TOW * 3600
		+ coordinates.minute * 60
		+ coordinates.second;
	    timestamp_TOW =
		timestamp_TOW * 1000
		+ coordinates.nano / 1000000;

	    ++GNSS_sample_number;
#if PRINT_GNSS_RATE
	      delta = coordinates.nano - old;
	      if( delta < 0)
		delta += 1000000000;

	      if( delta != old_delta)
		{
		  old_delta = delta;
		  printf("@ %d GNSS rate: %3.6f\n", timestamp_TOW, delta);
		}
	      old = coordinates.nano;
#endif
	  }
	  break;
// ***********************************************************************************************************
	case GNSS_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    if (data_size_words * sizeof(uint32_t) != sizeof(GNSS_coordinates_t))
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    memcpy ((uint8_t*) &(coordinates), (uint8_t*) (input_buffer + 1),
		    data_size_words * sizeof(uint32_t));

	    if (feed_GNSS_epoch (sample_index))
	      {
		new_input.type = D_GNSS_DATA; // always report as d-GNSS !
		new_input.data = &coordinates;
		organizer->on_new_information (new_input);
		coordinates.sat_fix_type = sat_fix_type_logged; // restored after a simulated no-fix epoch
	      }
#if EXPORT_PARQUET_FILE
	    utc_time_of_week.on_GNSS (coordinates);
#endif

	    timestamp_TOW =
		coordinates.day * 24
		+ coordinates.hour;
	    timestamp_TOW =
		timestamp_TOW * 3600
		+ coordinates.minute * 60
		+ coordinates.second;
	    timestamp_TOW =
		timestamp_TOW * 1000
		+ coordinates.nano / 1000000;

	    ++GNSS_sample_number;
#if PRINT_GNSS_RATE
	      float delta = coordinates.nano - old;
	      if( delta < 0)
		delta += 1000000000;

	      if( delta != old_delta)
		{
		  old_delta = delta;
		  printf("@ %d GNSS rate: %3.6f\n", timestamp_TOW, delta);
		}
	      old = coordinates.nano;
#endif
	  }
	  break;
// ***********************************************************************************************************
	case GNSS_ACC: // receiver accuracy, logged before the GNSS record of the same epoch
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;
	    GNSS_noise_t GNSS_noise;
	    if( data_size_words * sizeof(uint32_t) != sizeof(GNSS_noise_t))
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }
	    if (simulated_GNSS_outage (sample_index))
	      break;
	    memcpy ((uint8_t*) &GNSS_noise, (uint8_t*) data_start, sizeof(GNSS_noise_t));
	    new_input.type = GNSS_ACC;
	    new_input.data = &GNSS_noise;
	    organizer->on_new_information (new_input);
	    ++GNSS_accuracy_records;
	  }
	  break;
// ***********************************************************************************************************
	case D_GNSS_ACC: // D-GNSS baseline accuracy: information only
	  ++D_GNSS_accuracy_records;
	  break;
// ***********************************************************************************************************
	case SENSOR_STATUS:
	  {
	    if(record_header.total_size == 2)
	      system_state = input_buffer[1]; // the data word, input_buffer[0] is the record header
	      else
		printf ("\nRECORD IGNORED, HEAD=%08x\n", input_buffer[0]);
	  }
	  break;
	}
    }

  if (organizer == 0) // no configuration record read
    {
      printf ("\nNo EEPROM configuration found in %s: nothing processed\n", argv[1]);
#if EXPORT_PARQUET_FILE
      parquet_file.close ();
#endif
      exit (-1);
    }

  organizer->cleanup_after_landing(); // latest here

  {
    float static_error[2];
    if (permanent_data_file.retrieve_data (STATIC_PRESSURE_ERROR, 2, static_error))
      printf ("Static pressure error stored: c = %+.4f, lag = %.3f s\n",
	      (double) static_error[0], (double) static_error[1]);
    else
      printf ("Static pressure error: nothing stored\n");
  }

  if (GNSS_outage_simulation.active)
    printf ("Simulated GNSS outages: %u, handled by the navigator's GNSS-free fallback: %u\n",
	    GNSS_outage_simulation.outages, organizer->get_navigator ().get_GNSS_outages ());

  printf ("\n%d records in, %d ext_mag_records,  %d records out\n", records,
	  x_mag_records, records_out);
  if( GNSS_accuracy_records or D_GNSS_accuracy_records)
    printf ("%u GNSS accuracy records, %u D-GNSS accuracy records\n",
	    GNSS_accuracy_records, D_GNSS_accuracy_records);
#if EXPORT_PARQUET_FILE
  parquet_file.close (); // explicitly: exit() below skips destructors
#endif

  // configuration output next to the input file, "." if the input path has no directory
  std::string directory (argv[1]);
  const size_t slash = directory.rfind ('/');
  directory = (slash == std::string::npos) ? std::string (".") : directory.substr (0, slash);
  write_EEPROM_dump (&directory[0]);
  write_permanent_data_file (argv[1]);

  exit (0);
}
