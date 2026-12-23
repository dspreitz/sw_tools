/***********************************************************************//**
 * @file		EEPROM_emulation.cpp
 * @brief		Replacement on the PC for the nonvolatile memory of the micro-controller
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
#include "assert.h"
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "math.h"
#include "system_configuration.h"
#include "ascii_support.h"
#include "persistent_data.h"
#include "persistent_data_file.h"
#include "EEPROM_emulation.h"

using namespace std;

EEPROM_file_system_node permanent_data_file_storage[EEPROM_FILE_SYSTEM_SIZE];


EEPROM_file_system <LOWEST_UNUSED_EEPROM_ID> permanent_data_file;

void FLASH_write( uint32_t * dest, uint32_t * source, unsigned n_words, bool)
{
  memcpy( dest, source, n_words * sizeof( uint32_t));
}

#include <istream>
#include <string>

config_param_type config_parameters[EEPROM_PARAMETER_ID_END];

float configuration (EEPROM_PARAMETER_ID id)
{
  if( permanent_data_file.in_use())
    {
      float value;
      bool result = permanent_data_file.retrieve_data (id, 1, (uint32_t *)&value);
      if (result)
	return value;
      else
	{
	  uint8_t value;
	  result = permanent_data_file.retrieve_data (id, value);
	  assert( result);
	  return value;
	}
    }
  else
    {
      if (id < EEPROM_PARAMETER_ID_END && config_parameters[id].identifier == id)
	return config_parameters[id].value;
      else
	return 0.0f;
    }
}

const persistent_data_t * find_parameter_from_ID( EEPROM_PARAMETER_ID id);

bool read_EEPROM_value( EEPROM_PARAMETER_ID id, float &value)
{
	if( id < EEPROM_PARAMETER_ID_END && config_parameters[id].identifier == id)
	{
		value = config_parameters[id].value;
		return false;
	}

	return true;
}

bool write_EEPROM_value( EEPROM_PARAMETER_ID id, float value)
{
  assert( id < EEPROM_PARAMETER_ID_END);
#if EEPROM_WRITES_LOGGED
  float old_value = config_parameters[id].value;
  cout << "EEPROM(" << id << ")=" << old_value << "->" << value << endl;
#endif
  config_parameters[id].value = value;
  config_parameters[id].identifier = id;
  return true; // success, as in the firmware (ensure_EEPROM_parameter_integrity() stops on false)
}

bool EEPROM_initialize( void)
{
  return true;
}

int
read_identifier (const char *s)
{
  if (s[2] != ' ')
    return EEPROM_PARAMETER_ID_END;
  int identifier = atoi (s);
  if ((identifier > 0) && (identifier < EEPROM_PARAMETER_ID_END))
    return identifier;
  return EEPROM_PARAMETER_ID_END; // error
}
bool lock_EEPROM(bool)
{
  return true; // just a stub
}

int read_EEPROM_file (char *basename)
{
  char buf[200];
  strcpy (buf, basename);
  strcat (buf, ".EEPROM");

#ifdef _WIN32  // This flag is set when compiling for Windows
  char *line = NULL;
  const persistent_data_t *param;
  ifstream inFile;
  string sline;

  inFile.open(buf);
#else
  FILE *fp = fopen(buf, "r");
  if (fp == NULL)
    return (EXIT_FAILURE);

  char *line = NULL;
  size_t len = 0;
  const persistent_data_t *param;
#endif
  bool read_from_file[EEPROM_PARAMETER_ID_END] = { false };

#ifdef _WIN32
  for (getline(inFile, sline);
       sline.length();
       getline(inFile, sline)) {
    line = (char *) sline.c_str();
#else
  while ((getline(&line, &len, fp)) != -1)
    {
#endif

    bool new_format = false;
    EEPROM_PARAMETER_ID identifier = (EEPROM_PARAMETER_ID)read_identifier(line);
    if (identifier == EEPROM_PARAMETER_ID_END)
      {
	// if the line starts with the parameter name
	param = find_parameter_from_name( line);
	new_format = true;
      }
    else
	param = find_parameter_from_ID(identifier);

    if( param == 0)
      continue;

    identifier = param->id;

    const char *name = param->mnemonic;
    if( ( ! new_format) && identifier == SENS_TILT_PITCH && 0 == strncmp( line + 3, "SensTilt_Nick", 13))
      name = "SensTilt_Nick"; // name used by firmware 0.0.1 (2022)
    unsigned name_len = strlen( name);

    if(
	( ! new_format)
	&&
	(0 != strncmp( name, (const char *)line + 3, name_len))
      )
      continue;

    float value;

      if ( new_format)
	{
	if( line[name_len + 1] != '=')
	    continue;
	value = atof(line + name_len + 3 );
	}
      else
	{
	  if( line[name_len + 4] != '=')
	    continue;
	  value = atof(line + name_len + 6 );
	}


    config_parameters[identifier].identifier = identifier;
    config_parameters[identifier].value = value;
    read_from_file[identifier] = true;

#ifdef _WIN32 // This flag is set when compiling for Windows
  }
  inFile.close();
#else 
  }
  fclose (fp);
  if (line)
    free (line);
#endif

  // Firmware before the EEPROM rework of 2023-03 (e.g. 0.0.1-xx, *.f50 logs) wrote the angles in radians and
  // the time constants as filter coefficients f / fs (Vario_TC 4.6e-3 for 2 s at 100 Hz).
  // A Vario_TC below 0.1 identifies these units: the angles are taken as they are and the
  // coefficients are dropped, so the current defaults (in seconds) apply.
  bool legacy_units = read_from_file[VARIO_TC] && ( config_parameters[VARIO_TC].value < 0.1f);
  if( legacy_units)
    printf ("%s: firmware 2022 units, angles in radians, time constants replaced by defaults\n", buf);

  for( unsigned id = 0; id < EEPROM_PARAMETER_ID_END; ++id)
    {
      if( ! read_from_file[id])
	continue;
      if( legacy_units && ( id == VARIO_TC || id == VARIO_INT_TC || id == WIND_TC || id == MEAN_WIND_TC))
	{
	  config_parameters[id].identifier = EEPROM_PARAMETER_ID_END; // = not available
	  continue;
	}
      const persistent_data_t *p = find_parameter_from_ID( (EEPROM_PARAMETER_ID)id);
      if( p && p->is_an_angle && ! legacy_units)
	config_parameters[id].value *= (M_PI / 180.0);
    }

  return 0;
}

bool write_EEPROM_dump( char * basename)
{
  char buffer[200];
  char *next = buffer;

  strcpy(buffer, basename);
  strcat( buffer, "/config.EEPROM");
  ofstream outfile ( buffer, ios::out | ios::binary | ios::ate);
  if ( ! outfile.is_open ())
    return true;

  for( unsigned index = 0; index < PERSISTENT_DATA_ENTRIES; ++index)
    {
      float value;
      bool result = read_EEPROM_value( PERSISTENT_DATA[index].id, value);
      if( ! result)
	{
	  if( PERSISTENT_DATA[index].is_an_angle)
	    value *= 180.0 / M_PI; // format it human readable

	  next = buffer;
	  append_string( next, PERSISTENT_DATA[index].mnemonic);
	  append_string (next," = ");
	  next = my_ftoa (next, value);
	  *next++='\r';
	  *next++='\n';
	  *next=0;

	  outfile.write ( (const char *)buffer, next-buffer);
	}
      }

  outfile.close ();
  return false;
}




