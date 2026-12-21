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
#include <fenv.h>

// The converted file looks like one written by the current firmware (FLEXIBLE_LOG_FILE_FORMAT_VERSION 2):
// FILE_FORMAT_VERSION, LARUS_DESCRIPTION (from the *.EEPROM text), EEPROM_FILE, SENSOR_STATUS,
// then per 10 ms sample IMU_DATA, PRESSURE_DATA, SUPPLEMENTARY_DATA and per GNSS epoch GNSS_ACC + (D_)GNSS_DATA.
// The *.f37 data carry no time stamps: the IMU and pressure records get a local 10 ms clock.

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

//! read firmware version, hardware ID and flash SHA256 from the *.EEPROM text the firmware wrote with the log
static bool read_larus_description( const char *EEPROM_path, larus_description_t &d)
{
  memset( &d, 0, sizeof( d));
  FILE *fp = fopen( EEPROM_path, "r");
  if( fp == 0)
    return false;

  bool have_firmware = false, have_hardware = false;
  char line[200];
  unsigned SHA_lines_expected = 0;
  while( fgets( line, sizeof( line), fp))
    {
      strip_line_end( line);
      if( SHA_lines_expected > 0) // two lines with 16 hex bytes each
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

int main (int argc, char *argv[])
{
#ifndef _WIN32
  // avoid using FE_UNDERFLOW as it may occur occasionally when filters decay
  feenableexcept ( FE_DIVBYZERO | FE_INVALID | FE_OVERFLOW);
#endif

  if ((argc != 2))
    {
      printf ("usage: %s infile.f37\n"
	      "writes infile.lrsx, reads infile.EEPROM (configuration, firmware and hardware ID)\n", argv[0]);
      return -1;
    }

  char base_path[256];
  if( strlen( argv[1]) >= sizeof( base_path) - 8)
    {
      cout << "File path too long\n";
      return -1;
    }
  strcpy( base_path, argv[1]);
  char *extension = strrchr (base_path, '.');
  if (extension == 0 || strcmp (extension, ".f37") != 0)
    {
      cout << "Invalid file extension\n";
      return -1;
    }
  *extension = 0;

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
  strcpy( path, base_path);
  strcat( path, ".EEPROM");
  larus_description_t description;
  bool have_description = read_larus_description( path, description);
  if( have_description)
    printf( "Firmware: %s\nHardware: %08x%08x%08x%08x\n", description.firmware,
	    description.hardware_id[0], description.hardware_id[1], description.hardware_id[2], description.hardware_id[3]);
  else
    printf( "%s: no firmware / hardware ID found, LARUS_DESCRIPTION not written\n", path);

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

  { // all valid EEPROM content packed as one record, as in the firmware
#define FLASH_DATA_COPY_SIZE_WORDS 128
    uint32_t flash_data_copy[FLASH_DATA_COPY_SIZE_WORDS];
    EEPROM_file_system <LOWEST_UNUSED_EEPROM_ID> flash_data_file(
	(EEPROM_file_system_node *)flash_data_copy, (EEPROM_file_system_node *)flash_data_copy+FLASH_DATA_COPY_SIZE_WORDS);
    flash_data_file.import_all_data( permanent_data_file, false);
    append ( EEPROM_FILE, flash_data_copy, flash_data_file.get_size() / sizeof(uint32_t));
  }

  streampos size = file.tellg ();
  unsigned records = size / sizeof(legacy_observations_type);
  legacy_observations_type *in_data = (legacy_observations_type*) new char[size];
  file.seekg (0, ios::beg);
  file.read ((char*) in_data, size);
  file.close ();

  // fake system state in lack of hardware information
  system_state = GNSS_AVAILABLE | MTI_SENSOR_AVAILABE | MS5611_STATIC_AVAILABLE | PITOT_SENSOR_AVAILABLE;
  bool system_state_written = false;

  int32_t local_clock_ms = 0; // the f37 samples are 10 ms apart, 0 would mean "no data yet" to the organizer
  int32_t nano = 0;
  unsigned GNSS_records = 0, D_GNSS_records = 0;

  for (unsigned i = 0; i < records; ++i)
    {
      const measurement_data_t &m = in_data[i].m;
      const legacy_coordinates_t &l = in_data[i].c;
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

  delete[] (char *)in_data;
  flex_file.close ();
  printf ("%d samples, %d GNSS + %d D-GNSS epochs -> %s\n", records, GNSS_records, D_GNSS_records, path);
  return 0;
}
