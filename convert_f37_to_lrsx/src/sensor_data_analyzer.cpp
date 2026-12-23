/***********************************************************************//**
 * @file		sensor_data_analyzer.cpp
 * @brief		converter: legacy *.f37 flight log (+ *.EEPROM) -> *.lrsx in the current flexible file format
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


#include <iostream>
#include <fstream>
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "system_configuration.h"
#include "persistent_data_file_emulation.h"
#include "data_structures.h"
#include "persistent_data.h"
#include "persistent_data_file.h"
#include "EEPROM_emulation.h"
#include "system_state.h"
#include "flexible_log_file_implementation.h"
#include "compass_calibrator_3D.h"
#include "mutex_implementation.h"
#include "NAV_tuning_parameters.h"
#include <fenv.h>
#include <math.h>
#include <vector>

// The converted file looks like one written by the current firmware (FLEXIBLE_LOG_FILE_FORMAT_VERSION 2):
// FILE_FORMAT_VERSION, LARUS_DESCRIPTION (from the *.EEPROM text), EEPROM_FILE, SENSOR_STATUS,
// then per 10 ms sample IMU_DATA, PRESSURE_DATA, SUPPLEMENTARY_DATA and per GNSS epoch GNSS_ACC + (D_)GNSS_DATA.
// The *.f37 data carry no time stamps: the IMU and pressure records get a local 10 ms clock.
//
// *.f50 (firmware 2022, e.g. 0.0.1-63): the same plus a low-cost IMU, a second absolute pressure sensor and
// ambient air data (WITH_DENSITY_DATA). Only the fields of the *.f37 layout are converted.

#pragma pack(push, 1)
//! measurement data of the *.f50 format
typedef struct
{
  float3vector acc;		//!< XSENSE MTi1 IMU
  float3vector gyro;
  float3vector mag;
  float3vector lowcost_acc;
  float3vector lowcost_gyro;
  float3vector lowcost_mag;
  float pitot_pressure;
  float static_pressure;
  float absolute_pressure;	//!< second MS5611 on the PCB
  float static_sensor_temperature;
  float absolute_sensor_temperature;
  float supply_voltage;
  float outside_air_temperature;
  float outside_air_humidity;	//!< 0.0 .. 1.0
} measurement_data_f50_t;

//! one 10 ms sample of the *.f50 format
typedef struct
{
  measurement_data_f50_t m;
  legacy_coordinates_t c;
} observations_f50_t;
#pragma pack(pop)

static_assert( sizeof( legacy_observations_type) == 37 * sizeof( float), "*.f37 record size");
static_assert( sizeof( observations_f50_t) == 50 * sizeof( float), "*.f50 record size");

//! *.f50 sample -> *.f37 layout
static void f50_to_f37( const observations_f50_t &in, legacy_observations_type &out)
{
  out.m.acc = in.m.acc;
  out.m.gyro = in.m.gyro;
  out.m.mag = in.m.mag;
  out.m.pitot_pressure = in.m.pitot_pressure;
  out.m.static_pressure = in.m.static_pressure;
  out.m.static_sensor_temperature = in.m.static_sensor_temperature;
  out.m.supply_voltage = in.m.supply_voltage;
  out.c = in.c;
}

//! sample i of the raw *.f37 / *.f50 data in the *.f37 layout
static void get_sample( const char *in_data, unsigned i, bool f50_format, legacy_observations_type &sample)
{
  if( f50_format)
    {
      observations_f50_t f50_sample;
      memcpy( (void *)&f50_sample, in_data + (size_t)i * sizeof( observations_f50_t), sizeof( f50_sample));
      f50_to_f37( f50_sample, sample);
    }
  else
    memcpy( (void *)&sample, in_data + (size_t)i * sizeof( legacy_observations_type), sizeof( sample));
}

#define SAMPLES_PER_SECOND		100	//!< the IMU samples are 10 ms apart
#define TRIM_MARGIN_S			180	//!< data kept before the takeoff and after the landing / s
#define AIRBORNE_CONFIRMATION_S		10	//!< the ground speed must stay above AIRBORNE_TRIGGER_SPEED this long

//! find the flight(s) in the log: the start of the first and the end of the last period in which
//! the GNSS ground speed stays above AIRBORNE_TRIGGER_SPEED with a sat fix for AIRBORNE_CONFIRMATION_S
//! (the same criterion as the sensor_data_analyzer's takeoff finder)
class flight_finder_t
{
public:
  //! feed one GNSS epoch
  //! @param sample index of the current IMU sample
  //! @param date_time year (2 digits), month, day, hour, minute, second
  void on_GNSS( unsigned sample, uint8_t sat_fix_type, float v_north, float v_east, const uint8_t *date_time)
  {
    // some logs contain garbage GNSS data: test before computing (floating point exceptions are enabled)
    bool valid = ( sat_fix_type & SAT_FIX) && isfinite( v_north) && isfinite( v_east)
	&& fabsf( v_north) < 1000.0f && fabsf( v_east) < 1000.0f;
    if( not valid || ( v_north * v_north + v_east * v_east < AIRBORNE_TRIGGER_SPEED * AIRBORNE_TRIGGER_SPEED))
      {
	fast = false;
	return;
      }
    if( not fast)
      {
	fast = true;
	fast_since = sample;
	memcpy( fast_since_time, date_time, sizeof( fast_since_time));
      }
    if( sample - fast_since >= AIRBORNE_CONFIRMATION_S * SAMPLES_PER_SECOND)
      {
	if( not found)
	  {
	    takeoff = fast_since;
	    memcpy( takeoff_time, fast_since_time, sizeof( takeoff_time));
	  }
	landing = sample;
	found = true;
      }
  }

  //! samples to keep: [first, end)
  void get_window( unsigned samples, bool keep_all, unsigned &first, unsigned &end) const
  {
    first = 0;
    end = samples;
    if( keep_all)
      {
	printf ("all data kept\n");
	return;
      }
    if( not found)
      {
	printf ("no flight found: all data kept\n");
	return;
      }
    const unsigned margin = TRIM_MARGIN_S * SAMPLES_PER_SECOND;
    first = takeoff > margin ? takeoff - margin : 0;
    end = samples - landing > margin ? landing + margin : samples;
    printf ("takeoff at %.1f s, landing at %.1f s: keeping %.1f s .. %.1f s of %.1f s\n",
	    (double)takeoff / SAMPLES_PER_SECOND, (double)landing / SAMPLES_PER_SECOND,
	    (double)first / SAMPLES_PER_SECOND, (double)end / SAMPLES_PER_SECOND,
	    (double)samples / SAMPLES_PER_SECOND);
    printf ("takeoff UTC 20%02u-%02u-%02u %02u:%02u:%02u, flight time %.1f min\n",
	    takeoff_time[0], takeoff_time[1], takeoff_time[2], takeoff_time[3], takeoff_time[4], takeoff_time[5],
	    (double)( landing - takeoff) / SAMPLES_PER_SECOND / 60.0);
  }

private:
  bool found = false;
  bool fast = false;
  unsigned takeoff = 0, landing = 0, fast_since = 0;
  uint8_t takeoff_time[6] = { 0};
  uint8_t fast_since_time[6] = { 0};
};

//! find the flight in *.f37 / *.f50 data
static void find_flight( const char *in_data, unsigned records, bool f50_format, flight_finder_t &finder)
{
  int32_t nano = 0;
  legacy_observations_type sample;
  for( unsigned i = 0; i < records; ++i)
    {
      get_sample( in_data, i, f50_format, sample);
      const legacy_coordinates_t &l = sample.c;
      if( l.nano == nano) // no new GNSS epoch
	continue;
      nano = l.nano;
      finder.on_GNSS( i, l.sat_fix_type, l.speed[NORTH], l.speed[EAST], &l.year);
    }
}

#define FLEX_BUF_SIZE 2048

uint32_t flex_buffer[FLEX_BUF_SIZE];
flexible_log_file_implementation_t flex_file (flex_buffer, FLEX_BUF_SIZE);

bool write_block( uint32_t * begin, uint32_t size_words)
{
  return flex_file.write_block( begin, size_words);
}

extern EEPROM_file_system <LOWEST_UNUSED_EEPROM_ID> permanent_data_file;

// referenced by the lib, not used here
Mutex_Wrapper_Type my_mutex;
void signal_logger_event( unsigned) {}
magnetic_calculation_data_t temporary_mag_calculation_data;
compass_calibrator_3D_t compass_calibrator_3D( temporary_mag_calculation_data);
compass_calibrator_3D_t external_compass_calibrator_3D( temporary_mag_calculation_data);
void trigger_compass_calibrator_3D_calculation( bool) {}
uint32_t UNIQUE_ID[4]={ 0x4711, 0, 0, 0};
uint32_t system_state;

using namespace std;

static void append( flexible_log_file_record_type type, const void *data, unsigned size_words)
{
  flex_file.append_record( type, (uint32_t *)data, size_words, flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION);
}

template <typename t> static void append( flexible_log_file_record_type type, const t &data)
{
  static_assert( sizeof( t) % sizeof( uint32_t) == 0, "record size must be a multiple of 4 bytes");
  append( type, &data, sizeof( t) / sizeof( uint32_t));
}

//! LARUS_DESCRIPTION record layout, as written by the firmware (communicator.cpp)
typedef struct
{
  char firmware[32];		//!< GIT_TAG_INFO, zero terminated
  uint32_t hardware_id[4];	//!< UNIQUE_ID[0..3]
  uint8_t flash_SHA256[32];	//!< SHA256 digest of the flash program
} larus_description_t;

static bool hex_bytes( const char *text, uint8_t *bytes, unsigned n)
{
  for( unsigned i = 0; i < n; ++i)
    {
      char pair[3] = { text[2 * i], text[2 * i + 1], 0};
      char *end;
      bytes[i] = (uint8_t)strtoul( pair, &end, 16);
      if( end != pair + 2)
	return false;
    }
  return true;
}

static void strip_line_end( char *line)
{
  char *p = line + strlen( line);
  while( p > line && ( p[-1] == '\n' || p[-1] == '\r' || p[-1] == ' '))
    *--p = 0;
}

//! read firmware version, hardware ID and flash SHA256 from the *.EEPROM text the firmware wrote with the log.
//! Firmware 2022 wrote a header without keys: line 1 GIT_TAG_INFO, line 2 UNIQUE_ID[0] as 8 hex digits.
static bool read_larus_description( const char *EEPROM_path, larus_description_t &d)
{
  memset( &d, 0, sizeof( d));
  FILE *fp = fopen( EEPROM_path, "r");
  if( fp == 0)
    return false;

  bool have_firmware = false, have_hardware = false;
  bool old_header = false;
  unsigned line_number = 0;
  char line[200];
  unsigned SHA_lines_expected = 0;
  while( fgets( line, sizeof( line), fp))
    {
      strip_line_end( line);
      ++line_number;
      if( line_number == 1 && line[0] != 0 && strchr( line, '=') == 0)
	{
	  const char *tag = line;
	  if( strncmp( tag, "-e ", 3) == 0) // some builds wrote the "echo -e" option into GIT_TAG_INFO
	    tag += 3;
	  strncpy( d.firmware, tag, sizeof( d.firmware) - 1);
	  have_firmware = old_header = true;
	}
      else if( line_number == 2 && old_header && strlen( line) == 8)
	{
	  char *end;
	  d.hardware_id[0] = (uint32_t)strtoul( line, &end, 16);
	  have_hardware = ( end == line + 8);
	}
      else if( SHA_lines_expected > 0) // two lines with 16 hex bytes each
	{
	  if( strlen( line) != 32 || not hex_bytes( line, d.flash_SHA256 + 16 * ( 2 - SHA_lines_expected), 16))
	    {
	      printf( "%s: bad SHA256 line \"%s\"\n", EEPROM_path, line);
	      memset( d.flash_SHA256, 0, sizeof( d.flash_SHA256));
	      SHA_lines_expected = 0;
	    }
	  else
	    --SHA_lines_expected;
	}
      else if( strncmp( line, "SHA256(Flash Program)", 21) == 0)
	SHA_lines_expected = 2;
      else if( strncmp( line, "Fw = ", 5) == 0)
	{
	  strncpy( d.firmware, line + 5, sizeof( d.firmware) - 1);
	  have_firmware = true;
	}
      else if( strncmp( line, "Hw = ", 5) == 0)
	{
	  const char *hex = line + 5;
	  if( strlen( hex) != 32)
	    continue;
	  bool ok = true;
	  for( unsigned i = 0; i < 4; ++i)
	    {
	      char word[9];
	      memcpy( word, hex + 8 * i, 8);
	      word[8] = 0;
	      char *end;
	      d.hardware_id[i] = (uint32_t)strtoul( word, &end, 16);
	      ok = ok && ( end == word + 8);
	    }
	  have_hardware = ok;
	}
    }
  fclose( fp);
  return have_firmware && have_hardware;
}

//! firmware and hardware ID from foo.EEPROM or (firmware 2022) foo.f50.EEPROM
static bool find_larus_description( const char *in_path, const char *base_path, larus_description_t &d)
{
  char path[256];
  strcpy( path, base_path);
  strcat( path, ".EEPROM");
  if( read_larus_description( path, d))
    return true;
  strcpy( path, in_path);
  strcat( path, ".EEPROM");
  return read_larus_description( path, d);
}

static void print_larus_description( const larus_description_t &d)
{
  printf( "Firmware: %s\nHardware: %08x%08x%08x%08x\n", d.firmware,
	  d.hardware_id[0], d.hardware_id[1], d.hardware_id[2], d.hardware_id[3]);
}

//! all valid EEPROM content packed as one record, as in the firmware
static void append_EEPROM_file( void)
{
#define FLASH_DATA_COPY_SIZE_WORDS 128
  uint32_t flash_data_copy[FLASH_DATA_COPY_SIZE_WORDS];
  EEPROM_file_system <LOWEST_UNUSED_EEPROM_ID> flash_data_file(
      (EEPROM_file_system_node *)flash_data_copy, (EEPROM_file_system_node *)flash_data_copy+FLASH_DATA_COPY_SIZE_WORDS);
  flash_data_file.import_all_data( permanent_data_file, false);
  append ( EEPROM_FILE, flash_data_copy, flash_data_file.get_size() / sizeof(uint32_t));
}

//! one verified record of an *.lrsx file
typedef struct
{
  size_t position;	//!< word index of the record header
  uint8_t type;
  uint8_t data_words;
} lrsx_record_t;

//! *.lrsx (format version 1 or 2) -> *.lrsx in the present format, trimmed to the flight
//! Record verification and format detection as in the sensor_data_analyzer.
//! Version 1 records without time stamps (BASIC_SENSOR_DATA, MAGNETOMETER_DATA, FLIGHT_EVENT) get the
//! 10 ms clock of the IMU samples, GNSS records get a zero GNSS_ACC (= not reported) if the log has none.
static int convert_lrsx( const char *in_path, const char *base_path, bool keep_all)
{
  ifstream file (in_path, ios::in | ios::binary | ios::ate);
  if (!file.is_open ())
    {
      cout << "Unable to open file\n";
      return -1;
    }
  size_t size_words = (size_t)file.tellg () / sizeof( uint32_t);
  uint32_t *in_data = new uint32_t[size_words + 1];
  file.seekg (0, ios::beg);
  file.read ( (char *)in_data, size_words * sizeof( uint32_t));
  file.close ();

  // pass 1: verify the records
  std::vector <lrsx_record_t> records;
  unsigned version = 1;
  bool any_record_accepted = false;
  unsigned bad_records = 0, zero_size_headers = 0;
  for( size_t pos = 0; pos < size_words; )
    {
      uint32_t *record = in_data + pos;
      const record_header_t header = *(record_header_t *)record;
      if( header.total_size == 0) // cannot advance by its size: step over the header word
	{
	  ++zero_size_headers;
	  ++pos;
	  continue;
	}
      if( pos + header.total_size > size_words) // incomplete last record
	break;
      unsigned data_words = flexible_log_file_t::verify_record_get_size( record, version);
      // the sensor writes the format-switch record already in the new format
      if( data_words == 0 && header.record_type == FILE_FORMAT_VERSION)
	data_words = flexible_log_file_t::verify_record_get_size( record, flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION);
      // log files opened after a landing (firmware up to 0.8.1-147) lack the FILE_FORMAT_VERSION record
      if( data_words == 0 && not any_record_accepted && version != flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION)
	{
	  data_words = flexible_log_file_t::verify_record_get_size( record, flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION);
	  if( data_words != 0)
	    version = flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION;
	}
      if( data_words == 0)
	++bad_records;
      else
	{
	  any_record_accepted = true;
	  if( header.record_type == FILE_FORMAT_VERSION && data_words == 1)
	    version = record[1];
	  lrsx_record_t r = { pos, header.record_type, (uint8_t)data_words};
	  records.push_back( r);
	}
      pos += header.total_size;
    }
  printf ("lrsx format version %u, %u records, %u bad records, %u zero-size headers skipped\n",
	  version, (unsigned)records.size(), bad_records, zero_size_headers);

  // pass 2: content and flight
  bool have_EEPROM = false, have_description = false, have_GNSS_ACC = false;
  unsigned samples = 0;
  flight_finder_t finder;
  for( const lrsx_record_t &r : records)
    switch( r.type)
      {
      case EEPROM_FILE:
      case EEPROM_FILE_RECORD:
	have_EEPROM = true;
	break;
      case LARUS_DESCRIPTION:
	have_description = true;
	break;
      case GNSS_ACC:
	have_GNSS_ACC = true;
	break;
      case BASIC_SENSOR_DATA:
      case IMU_DATA:
	++samples;
	break;
      case GNSS_DATA:
      case D_GNSS_DATA:
	{
	  D_GNSS_coordinates_t c = D_GNSS_coordinates_t(); // a shorter GNSS_DATA record leaves the rest zero
	  size_t bytes = r.data_words * sizeof( uint32_t);
	  memcpy( (void *)&c, in_data + r.position + 1, bytes < sizeof( c) ? bytes : sizeof( c));
	  finder.on_GNSS( samples, c.sat_fix_type, c.velocity[NORTH], c.velocity[EAST], &c.year);
	}
	break;
      default:
	break;
      }

  unsigned first_sample, end_sample;
  finder.get_window( samples, keep_all, first_sample, end_sample);

  // pass 3: write
  char path[256];
  strcpy( path, base_path);
  strcat( path, "_v2.lrsx"); // never the input file
  if (not flex_file.open (path))
    {
      printf ("Unable to open output file\n");
      delete[] in_data;
      return -1;
    }
  uint32_t file_format_version = flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION;
  append( FILE_FORMAT_VERSION, file_format_version);

  if( not have_description) // older firmware: from the *.EEPROM text written with the log
    {
      larus_description_t description;
      if( find_larus_description( in_path, base_path, description))
	{
	  print_larus_description( description);
	  append( LARUS_DESCRIPTION, description);
	}
      else
	printf( "no firmware / hardware ID found, LARUS_DESCRIPTION not written\n");
    }
  if( not have_EEPROM) // older firmware: configuration from the *.EEPROM text
    {
      if( read_meta_data_file ( (char *)in_path))
	append_EEPROM_file();
      else
	printf ("no configuration found: the sensor_data_analyzer cannot process the output\n");
    }

  int32_t clock_ms = 0; // IMU clock for version 1 records
  unsigned sample = 0, samples_out = 0, GNSS_records = 0, D_GNSS_records = 0;
  for( const lrsx_record_t &r : records)
    {
      const uint32_t *data = in_data + r.position + 1;
      const bool is_sample = r.type == BASIC_SENSOR_DATA || r.type == IMU_DATA;
      if( is_sample && sample >= end_sample)
	break;
      const bool before = sample < first_sample;
      if( is_sample)
	++sample;

      switch( r.type)
	{
	case FILE_FORMAT_VERSION: // written above
	  break;
	// configuration and state: kept also before the cut
	case LARUS_DESCRIPTION:
	case EEPROM_FILE:
	case EEPROM_FILE_RECORD:
	case SENSOR_STATUS:
	case MEMORY_STATUS:
	  append( (flexible_log_file_record_type)r.type, data, r.data_words);
	  break;
	case BASIC_SENSOR_DATA:
	  {
	    measurement_data_t m;
	    if( before || r.data_words * sizeof( uint32_t) != sizeof( m))
	      break;
	    memcpy( (void *)&m, data, sizeof( m));
	    clock_ms += 10;

	    imu_data_timed_t imu;
	    imu.acc = m.acc;
	    imu.gyro = m.gyro;
	    imu.mag = m.mag;
	    imu.timestamp = clock_ms;
	    append( IMU_DATA, imu);

	    pressure_data_timed_t pressures;
	    pressures.dynamic_pressure = m.pitot_pressure;
	    pressures.absolute_pressure = m.static_pressure;
	    pressures.timestamp = clock_ms;
	    append( PRESSURE_DATA, pressures);

	    supplementary_data_t supplementary;
	    supplementary.sensor_temperature = m.static_sensor_temperature;
	    supplementary.supply_voltage = m.supply_voltage;
	    append( SUPPLEMENTARY_DATA, supplementary);
	    ++samples_out;
	  }
	  break;
	case IMU_DATA:
	  if( before)
	    break;
	  if( r.data_words * sizeof( uint32_t) == sizeof( imu_data_timed_t))
	    clock_ms = ((const imu_data_timed_t *)data)->timestamp;
	  append( IMU_DATA, data, r.data_words);
	  ++samples_out;
	  break;
	case MAGNETOMETER_DATA:
	  if( before)
	    break;
	  if( r.data_words * sizeof( uint32_t) == sizeof( float3vector)) // version 1: no time stamp
	    {
	      magnetometer_data_timed_t mag;
	      memcpy( (void *)&mag.induction, data, sizeof( float3vector));
	      mag.timestamp = clock_ms;
	      append( MAGNETOMETER_DATA, mag);
	    }
	  else
	    append( MAGNETOMETER_DATA, data, r.data_words);
	  break;
	case FLIGHT_EVENT:
	  if( before)
	    break;
	  if( r.data_words == 1) // version 1: no time stamp
	    {
	      uint32_t event[2] = { data[0], (uint32_t)clock_ms};
	      append( FLIGHT_EVENT, event, 2);
	    }
	  else
	    append( FLIGHT_EVENT, data, r.data_words);
	  break;
	case GNSS_DATA:
	case D_GNSS_DATA:
	  if( before)
	    break;
	  if( not have_GNSS_ACC)
	    {
	      GNSS_noise_t noise = GNSS_noise_t(); // zero = "not reported"
	      append( GNSS_ACC, noise);
	    }
	  append( (flexible_log_file_record_type)r.type, data, r.data_words);
	  if( r.type == D_GNSS_DATA)
	    ++D_GNSS_records;
	  else
	    ++GNSS_records;
	  break;
	default: // all other records unchanged
	  if( before)
	    break;
	  append( (flexible_log_file_record_type)r.type, data, r.data_words);
	  break;
	}
    }

  delete[] in_data;
  flex_file.close ();
  printf ("%u samples, %u GNSS + %u D-GNSS epochs -> %s\n", samples_out, GNSS_records, D_GNSS_records, path);
  return 0;
}

int main (int argc, char *argv[])
{
#ifndef _WIN32
  // avoid using FE_UNDERFLOW as it may occur occasionally when filters decay
  feenableexcept ( FE_DIVBYZERO | FE_INVALID | FE_OVERFLOW);
#endif

  bool keep_all = false;
  if( argc == 3 && strcmp( argv[1], "-a") == 0)
    {
      keep_all = true;
      argv[1] = argv[2];
      argc = 2;
    }
  if ((argc != 2))
    {
      printf ("usage: %s [-a] infile.f37 | infile.f50 | infile.lrsx\n"
	      "*.f37, *.f50: writes infile.lrsx, reads infile.EEPROM or infile.f50.EEPROM (configuration, firmware and hardware ID)\n"
	      "*.lrsx (format version 1 or 2): writes infile_v2.lrsx in the present format\n"
	      "data earlier than %u s before the takeoff and later than %u s after the landing are dropped,\n"
	      "-a: keep all data\n", argv[0], TRIM_MARGIN_S, TRIM_MARGIN_S);
      return -1;
    }

  char base_path[256];
  if( strlen( argv[1]) >= sizeof( base_path) - 16)
    {
      cout << "File path too long\n";
      return -1;
    }
  strcpy( base_path, argv[1]);
  char *extension = strrchr (base_path, '.');
  bool f50_format = extension != 0 && strcmp (extension, ".f50") == 0;
  bool lrsx_format = extension != 0 && strcmp (extension, ".lrsx") == 0;
  if (extension == 0 || ( strcmp (extension, ".f37") != 0 && not f50_format && not lrsx_format))
    {
      cout << "Invalid file extension, expecting .f37, .f50 or .lrsx\n";
      return -1;
    }
  *extension = 0;
  if( lrsx_format)
    return convert_lrsx( argv[1], base_path, keep_all);

  const unsigned record_size = f50_format ? sizeof( observations_f50_t) : sizeof( legacy_observations_type);

  ifstream file (argv[1], ios::in | ios::binary | ios::ate);
  if (!file.is_open ())
    {
      cout << "Unable to open file\n";
      return -1;
    }

  if (not read_meta_data_file (argv[1]))
    {
      printf ("Unable to open meta data file\n");
      return -1;
    }

  char path[256];
  larus_description_t description;
  bool have_description = find_larus_description( argv[1], base_path, description);
  if( have_description)
    print_larus_description( description);
  else
    printf( "%s: no firmware / hardware ID found, LARUS_DESCRIPTION not written\n", base_path);

  strcpy( path, base_path);
  strcat( path, ".lrsx");
  if (not flex_file.open (path))
    {
      printf ("Unable to open output file\n");
      return -1;
    }

  uint32_t file_format_version = flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION;
  append( FILE_FORMAT_VERSION, file_format_version);

  if( have_description)
    append( LARUS_DESCRIPTION, description);

  append_EEPROM_file();

  streampos size = file.tellg ();
  unsigned records = size / record_size;
  if( size % record_size)
    printf ("ignoring %u bytes after the last complete record\n", (unsigned)( size % record_size));
  char *in_data = new char[size];
  file.seekg (0, ios::beg);
  file.read ( in_data, size);
  file.close ();
  if( f50_format)
    printf ("*.f50: low-cost IMU, second pressure sensor and ambient air data are not converted\n");

  flight_finder_t finder;
  if( not keep_all)
    find_flight( in_data, records, f50_format, finder);
  unsigned first_sample, end_sample;
  finder.get_window( records, keep_all, first_sample, end_sample);

  // fake system state in lack of hardware information
  system_state = GNSS_AVAILABLE | MTI_SENSOR_AVAILABE | MS5611_STATIC_AVAILABLE | PITOT_SENSOR_AVAILABLE;
  bool system_state_written = false;

  int32_t local_clock_ms = 0; // the f37 samples are 10 ms apart, 0 would mean "no data yet" to the organizer
  int32_t nano = 0;
  unsigned GNSS_records = 0, D_GNSS_records = 0;

  legacy_observations_type sample;
  if( first_sample > 0) // the GNSS epoch current at the cut is not new: start with the next one
    {
      get_sample( in_data, first_sample - 1, f50_format, sample);
      nano = sample.c.nano;
    }
  for (unsigned i = first_sample; i < end_sample; ++i)
    {
      get_sample( in_data, i, f50_format, sample);
      const measurement_data_t &m = sample.m;
      const legacy_coordinates_t &l = sample.c;
      local_clock_ms += 10;

      uint32_t new_system_state = system_state;
      if( l.sat_fix_type & SAT_HEADING)
	new_system_state |= D_GNSS_AVAILABLE;
      else
	new_system_state &= ~D_GNSS_AVAILABLE;
      if( new_system_state != system_state || not system_state_written)
	{
	  system_state = new_system_state;
	  append( SENSOR_STATUS, system_state);
	  system_state_written = true;
	}

      imu_data_timed_t imu;
      imu.acc = m.acc;
      imu.gyro = m.gyro;
      imu.mag = m.mag;
      imu.timestamp = local_clock_ms;
      append( IMU_DATA, imu);

      pressure_data_timed_t pressures;
      pressures.dynamic_pressure = m.pitot_pressure;
      pressures.absolute_pressure = m.static_pressure;
      pressures.timestamp = local_clock_ms;
      append( PRESSURE_DATA, pressures);

      supplementary_data_t supplementary;
      supplementary.sensor_temperature = m.static_sensor_temperature;
      supplementary.supply_voltage = m.supply_voltage;
      append( SUPPLEMENTARY_DATA, supplementary);

      if (l.nano == nano) // no new GNSS epoch (10 Hz)
	continue;
      nano = l.nano;

      D_GNSS_coordinates_t c = D_GNSS_coordinates_t();
      c.latitude = l.latitude;
      c.longitude = l.longitude;
      c.GNSS_MSL_altitude = -l.position[DOWN];
      c.velocity = l.speed;
      c.speed_acc = l.speed_acc;
      c.year = l.year;
      c.month = l.month;
      c.day = l.day;
      c.hour = l.hour;
      c.minute = l.minute;
      c.second = l.second;
      c.SATS_number = l.SATS_number;
      c.sat_fix_type = l.sat_fix_type;
      c.nano = l.nano;
      c.geo_sep_dm = l.geo_sep_dm;
      c.relPosNED = l.relPosNED;
      c.relPosHeading = l.relPosHeading;

      GNSS_noise_t noise = GNSS_noise_t(); // not recorded in *.f37: zero = "not reported"
      append( GNSS_ACC, noise);

      if( (c.sat_fix_type & 0x03) == (SAT_FIX | SAT_HEADING))
	{
	  append( D_GNSS_DATA, &c, sizeof( D_GNSS_coordinates_t) / sizeof(uint32_t));
	  ++D_GNSS_records;
	}
      else
	{
	  append( GNSS_DATA, &c, sizeof( GNSS_coordinates_t) / sizeof(uint32_t));
	  ++GNSS_records;
	}
    }

  delete[] in_data;
  flex_file.close ();
  printf ("%u samples, %u GNSS + %u D-GNSS epochs -> %s\n", end_sample - first_sample, GNSS_records, D_GNSS_records, path);
  return 0;
}
