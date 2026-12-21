/***********************************************************************//**
 * @file		pitot_offset_finder.h
 * @brief		pre-processing pass: measure the pitot offset before takeoff (analyzer only)
 * @license 		This project is released under the GNU Public License GPL-3.0
 *
 * Averages the raw pitot pressure while the glider stands on the ground before
 * the takeoff: output samples (BASIC_SENSOR_DATA or IMU_DATA records, counted as
 * in find_takeoff_sample) in the window
 * [takeoff - PITOT_WINDOW_START_S, takeoff - PITOT_WINDOW_END_S)
 * with a GNSS fix and a ground speed below PITOT_STANDSTILL_SPEED.
 * The offset counts as constant if there are enough samples, the standard
 * deviation is small and the two halves of the window agree.
 **************************************************************************/

#ifndef SRC_PITOT_OFFSET_FINDER_H_
#define SRC_PITOT_OFFSET_FINDER_H_

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <fstream>
#include <vector>
#include "GNSS.h"
#include "data_structures.h"
#include "flexible_file_format.h"
#include "flexible_log_file.h"

#define PITOT_WINDOW_START_S	135	//!< window start before the takeoff / s
#define PITOT_WINDOW_END_S	15	//!< window end before the takeoff / s (the takeoff roll starts ~15 s before the takeoff trigger)
#define PITOT_STANDSTILL_SPEED	1.0f	//!< GNSS ground speed limit / m/s
#define PITOT_MIN_SAMPLES	3000	//!< at least 30 s of standstill data
#define PITOT_MAX_STDDEV	4.0f	//!< Pa
#define PITOT_MAX_HALF_DIFF	3.0f	//!< Pa, difference of the means of the first and the second half

struct pitot_offset_result_t
{
  unsigned samples;
  float mean;
  float stddev;
  float half_difference; //!< mean( second half) - mean( first half)
  bool constant;	 //!< usable as pitot offset
};

//! @return false if there are no standstill samples in the window
inline bool find_pitot_offset (const char *file_name, unsigned takeoff_sample, pitot_offset_result_t &result)
{
  const unsigned BUFFER_WORDS = 256; // record_header_t::total_size is 8 bit
  memset (&result, 0, sizeof(result));

  if (takeoff_sample < PITOT_WINDOW_END_S * 100)
    return false;
  const unsigned window_start = takeoff_sample > PITOT_WINDOW_START_S * 100 ? takeoff_sample - PITOT_WINDOW_START_S * 100 : 0;
  const unsigned window_end = takeoff_sample - PITOT_WINDOW_END_S * 100;

  std::ifstream file (file_name, std::ios::in | std::ios::binary);
  if (not file.is_open ())
    return false;

  uint32_t buffer[BUFFER_WORDS];
  unsigned LRSX_file_format_version = 1;
  unsigned sample_index = 0;
  bool standing_still = false; // GNSS fix and ground speed below the limit
  float pitot_pressure = 0.0f;
  bool pitot_valid = false;
  std::vector<float> samples;

  while (sample_index < window_end and file.read ((char*) buffer, sizeof(record_header_t)))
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

	case PRESSURE_DATA: // new format: pressure in its own record
	  if (data_size_words * sizeof(uint32_t) == sizeof(pressure_data_timed_t))
	    {
	      pressure_data_timed_t p;
	      memcpy (&p, buffer + 1, sizeof(p));
	      pitot_pressure = p.dynamic_pressure;
	      pitot_valid = true;
	    }
	  break;

	case BASIC_SENSOR_DATA: // old format: pressure in the sensor record
	  if (data_size_words * sizeof(uint32_t) == sizeof(measurement_data_t))
	    {
	      // only the pitot pressure is needed (measurement_data_t is not trivially copyable)
	      memcpy (&pitot_pressure, (uint8_t*) (buffer + 1) + offsetof(measurement_data_t, pitot_pressure), sizeof(float));
	      pitot_valid = true;
	    }
	  // fall through
	case IMU_DATA:
	  if (sample_index >= window_start and standing_still and pitot_valid)
	    samples.push_back (pitot_pressure);
	  ++sample_index;
	  break;

	case GNSS_DATA:
	case D_GNSS_DATA:
	  {
	    D_GNSS_coordinates_t c {}; // a shorter GNSS_DATA record leaves the rest zero
	    unsigned size = data_size_words * sizeof(uint32_t);
	    memcpy ((uint8_t*) &c, buffer + 1, size < sizeof(c) ? size : sizeof(c));
	    float ground_speed = sqrtf (c.velocity[NORTH] * c.velocity[NORTH] + c.velocity[EAST] * c.velocity[EAST]);
	    standing_still = ((c.sat_fix_type & 0x03) != SAT_FIX_NONE) and (ground_speed < PITOT_STANDSTILL_SPEED);
	  }
	  break;

	default:
	  break;
	}
    }

  const unsigned n = samples.size ();
  if (n == 0)
    return false;

  double sum = 0.0, sum_first = 0.0;
  for (unsigned i = 0; i < n; ++i)
    {
      sum += samples[i];
      if (i < n / 2)
	sum_first += samples[i];
    }
  const double mean = sum / n;
  double square_sum = 0.0;
  for (unsigned i = 0; i < n; ++i)
    square_sum += (samples[i] - mean) * (samples[i] - mean);

  result.samples = n;
  result.mean = (float) mean;
  result.stddev = (float) sqrt (square_sum / n);
  result.half_difference = n >= 2 ? (float) ((sum - sum_first) / (n - n / 2) - sum_first / (n / 2)) : 0.0f;
  result.constant = (n >= PITOT_MIN_SAMPLES) and (result.stddev <= PITOT_MAX_STDDEV)
      and (fabsf (result.half_difference) <= PITOT_MAX_HALF_DIFF);
  return true;
}

#endif /* SRC_PITOT_OFFSET_FINDER_H_ */
