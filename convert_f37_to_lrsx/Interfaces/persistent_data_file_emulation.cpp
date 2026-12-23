#include <iostream>
#include <fstream>
#include <chrono>
#include <thread>
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "persistent_data.h"
#include "persistent_data_file.h"
#include "persistent_data_file_emulation.h"
#include "EEPROM_emulation.h"
#include "data_structures.h"
#include "persistent_data.h"
#include "sensor_orientation_setup.h"

using namespace std;

extern EEPROM_file_system <LOWEST_UNUSED_EEPROM_ID> permanent_data_file;

//! binary EEPROM image "configuration_data_file.dat"
static bool read_configuration_data_file( const char *path)
{
  ifstream config_file (path, ios::in | ios::binary | ios::ate);
  if ( not config_file.is_open ())
    return false;

  streampos size = config_file.tellg ();
  if (size != (EEPROM_FILE_SYSTEM_SIZE * sizeof(uint32_t)))
    {
      printf ("%s : wrong file size\n", path);
      return false;
    }

  config_file.seekg (0, ios::beg);
  config_file.read ((char*) permanent_data_file_storage, size);
  config_file.close ();

  bool result = permanent_data_file.set_memory_to_existing_data( (uint32_t *)permanent_data_file_storage, (uint32_t *)(permanent_data_file_storage+EEPROM_FILE_SYSTEM_SIZE));
  if ( not result or not permanent_data_file.is_consistent ())
    {
      printf ("%s : data not consistent\n", path);
      return false;
    }
  return true;
}

//! EEPROM text dump "<basename>.EEPROM" as written by the firmware, migrated into the permanent data file
static bool read_EEPROM_text_file( char *basename)
{
  if (read_EEPROM_file (basename) != EXIT_SUCCESS)
    return false;

  ensure_EEPROM_parameter_integrity ();

  // migration of the EEPROM values into the configuration data file format

  bool result;
  float value;

  // use a temporary data file to fill in all found config parameters
  uint32_t temp_file_storage[1024];
  EEPROM_file_system <LOWEST_UNUSED_EEPROM_ID> temp_file;
  temp_file.initialize_memory_area( temp_file_storage, temp_file_storage+1024);

  value = configuration (SENS_TILT_ROLL);
  result = temp_file.store_data (SENS_TILT_ROLL, 1, &value);

  value = configuration (SENS_TILT_PITCH);
  result = temp_file.store_data (SENS_TILT_PITCH, 1, &value);

  value = configuration (SENS_TILT_YAW);
  result = temp_file.store_data (SENS_TILT_YAW, 1, &value);

  value = configuration (PITOT_OFFSET);
  result = temp_file.store_data (PITOT_OFFSET, 1, &value);

  value = configuration (PITOT_SPAN);
  result = temp_file.store_data (PITOT_SPAN, 1, &value);
  assert(result == true);

  value = configuration (QNH_OFFSET);
  result = temp_file.store_data (QNH_OFFSET, 1, &value);
  assert(result == true);

  value = configuration (VARIO_TC);
  result = temp_file.store_data (VARIO_TC, 1, &value);
  assert(result == true);

  value = configuration (VARIO_INT_TC);
  result = temp_file.store_data (VARIO_INT_TC, 1, &value);
  assert(result == true);

  value = configuration (VARIO_P_TC);
  result = temp_file.store_data (VARIO_P_TC, 1, &value);
  assert(result == true);

  value = configuration (WIND_TC);
  result = temp_file.store_data (WIND_TC, 1, &value);
  assert(result == true);

  value = configuration (MEAN_WIND_TC);
  result = temp_file.store_data (MEAN_WIND_TC, 1, &value);
  assert(result == true);

  value = configuration (HORIZON);
  result = temp_file.store_data (HORIZON, 1, &value);
  assert(result == true);

  value = configuration (GNSS_CONFIGURATION);
  result = temp_file.store_data (GNSS_CONFIGURATION, 1, &value);
  assert(result == true);

  value = configuration (ANT_BASELENGTH);
  result = temp_file.store_data (ANT_BASELENGTH, 1, &value);
  assert(result == true);

  value = configuration (ANT_SLAVE_DOWN);
  result = temp_file.store_data (ANT_SLAVE_DOWN, 1, &value);
  assert(result == true);

  value = configuration (ANT_SLAVE_RIGHT);
  result = temp_file.store_data (ANT_SLAVE_RIGHT, 1, &value);
  assert(result == true);

  temp_file.dump_all_entries ();

  // now we initialize the permanent data file
  permanent_data_file.initialize_memory_area(
	      (uint32_t *)permanent_data_file_storage,
	      (uint32_t *)(permanent_data_file_storage+EEPROM_FILE_SYSTEM_SIZE));

  // and copy all collected information into it
  permanent_data_file.import_all_data( temp_file);

  assert( permanent_data_file.is_consistent());
  return true;
}

/**
 * @brief read the configuration for the log file "file_path". Preference:
 * 1. configuration_data_file.dat (binary EEPROM image) in the same folder,
 * 2. config.EEPROM in the same folder (both: manual override for all logs in the folder),
 * 3. the *.EEPROM written by the firmware together with this log (same base name).
 * Nothing is written into the folder.
 */
bool read_meta_data_file (char *file_path)
{
  char path[512];
  if( strlen( file_path) + 32 > sizeof( path))
    {
      printf ("File path too long\n");
      return false;
    }

  strcpy (path, file_path);
  char *slash = strrchr (path, '/');
  if (slash != 0)
    slash[1] = 0;
  else
    path[0] = 0;
  char *directory_end = path + strlen( path);

  strcpy( directory_end, "configuration_data_file.dat");
  if( read_configuration_data_file( path))
    {
      printf ("\nconfiguration from %s\n", path);
      permanent_data_file.dump_all_entries ();
      return true;
    }

  strcpy( directory_end, "config");
  if( read_EEPROM_text_file (path))
    {
      printf ("\nconfiguration from %s.EEPROM\n", path);
      permanent_data_file.dump_all_entries ();
      return true;
    }

  strcpy (path, file_path);
  char *dot = strrchr (path, '.');
  if (dot)
    *dot = 0;
  if( read_EEPROM_text_file (path))
    {
      printf ("\nconfiguration from %s.EEPROM\n", path);
      permanent_data_file.dump_all_entries ();
      return true;
    }

  strcpy (path, file_path); // firmware 2022: foo.f50.EEPROM
  if( read_EEPROM_text_file (path))
    {
      printf ("\nconfiguration from %s.EEPROM\n", path);
      permanent_data_file.dump_all_entries ();
      return true;
    }

  printf ("None of the configuration files found\n");
  return false;
}

void write_permanent_data_file( char * file_name)
{
  assert( permanent_data_file.is_consistent() );
  char path[512];
  if( strlen( file_name) + 32 > sizeof( path))
    {
      printf ("File path too long\n");
      exit (-1);
    }
  strcpy( path, file_name);
  char * slash = strrchr( path, '/');
  assert( slash != 0);
  slash[1]=0;
  strcat( path, "configuration_data_file.dat");
  ofstream perm_data_file_stream (path, ios::out | ios::binary | ios::ate);
  if (!perm_data_file_stream.is_open ())
    {
      printf ("cannot open file : configuration_data_file.dat - closing");
      exit (0);
    }

  perm_data_file_stream.write ((const char*) permanent_data_file_storage, EEPROM_FILE_SYSTEM_SIZE * sizeof(uint32_t));
  perm_data_file_stream.close ();

  printf("permanent setup data:\n");
  permanent_data_file.dump_all_entries ();
}
