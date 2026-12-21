/***********************************************************************//**
 * @file		takeoff_finder.h
 * @brief		pre-processing pass: locate the takeoff in a log file (analyzer only)
 * @license 		This project is released under the GNU Public License GPL-3.0
 *
 * Reads the whole log once, before the actual processing, and returns the
 * index of the output sample (BASIC_SENSOR_DATA or IMU_DATA record, counted
 * from the start of the file) at which the takeoff happened.
 *
 * Takeoff: the first GNSS epoch of a period in which the ground speed stays
 * above AIRBORNE_TRIGGER_SPEED with a sat fix for TAKEOFF_CONFIRMATION_MS.
 * This works without the organizer and for both log formats.
 **************************************************************************/

#ifndef SRC_TAKEOFF_FINDER_H_
#define SRC_TAKEOFF_FINDER_H_

#include <stdint.h>
#include <string.h>
#include <fstream>
#include "GNSS.h"
#include "NAV_tuning_parameters.h"
#include "flexible_file_format.h"
#include "flexible_log_file.h"

//! @return true and the sample index of the takeoff, false if no takeoff has been found
inline bool find_takeoff_sample (const char *file_name, unsigned &takeoff_sample)
{
  const int32_t TAKEOFF_CONFIRMATION_MS = 10000;
  const unsigned BUFFER_WORDS = 256; // record_header_t::total_size is 8 bit

  std::ifstream file (file_name, std::ios::in | std::ios::binary);
  if (not file.is_open ())
    return false;

  uint32_t buffer[BUFFER_WORDS];
  unsigned LRSX_file_format_version = 1;
  unsigned sample_index = 0;

  bool candidate_valid = false;
  unsigned candidate_sample = 0;
  int64_t candidate_time_ms = 0;

  while (file.read ((char*) buffer, sizeof(record_header_t)))
    {
      record_header_t header = *(record_header_t*) buffer;
      if (header.total_size == 0)
	return false; // corrupt file: cannot advance

      unsigned data_size_bytes = (header.total_size - 1) * sizeof(uint32_t);
      if (not file.read ((char*) (buffer + 1), data_size_bytes))
	break; // EOF

      unsigned data_size_words = flexible_log_file_t::verify_record_get_size (buffer, LRSX_file_format_version);
      // the sensor writes the format-switch record already in the new format
      if ((data_size_words == 0) and (header.record_type == FILE_FORMAT_VERSION))
	data_size_words = flexible_log_file_t::verify_record_get_size (buffer, flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION);
      if (data_size_words == 0) // bad record, skipped as in the main pass
	continue;

      switch (header.record_type)
	{
	case FILE_FORMAT_VERSION:
	  if (data_size_words == 1)
	    LRSX_file_format_version = buffer[1];
	  break;

	case BASIC_SENSOR_DATA:
	case IMU_DATA:
	  ++sample_index;
	  break;

	case GNSS_DATA:
	case D_GNSS_DATA:
	  {
	    D_GNSS_coordinates_t c {}; // a shorter GNSS_DATA record leaves the rest zero
	    unsigned size = data_size_words * sizeof(uint32_t);
	    memcpy ((uint8_t*) &c, buffer + 1, size < sizeof(c) ? size : sizeof(c));

	    float ground_speed = sqrtf (c.velocity[NORTH] * c.velocity[NORTH] + c.velocity[EAST] * c.velocity[EAST]);
	    if (((c.sat_fix_type & 0x03) == SAT_FIX_NONE) or (ground_speed < AIRBORNE_TRIGGER_SPEED))
	      {
		candidate_valid = false;
		break;
	      }

	    int64_t time_ms = ((((int64_t) c.day * 24 + c.hour) * 60 + c.minute) * 60 + c.second) * 1000 + c.nano / 1000000;
	    if (not candidate_valid)
	      {
		candidate_valid = true;
		candidate_sample = sample_index;
		candidate_time_ms = time_ms;
	      }
	    else if (time_ms - candidate_time_ms >= TAKEOFF_CONFIRMATION_MS)
	      {
		takeoff_sample = candidate_sample;
		return true;
	      }
	    else if (time_ms < candidate_time_ms) // time jumped back: start over
	      candidate_valid = false;
	  }
	  break;

	default:
	  break;
	}
    }
  return false;
}

#endif /* SRC_TAKEOFF_FINDER_H_ */
