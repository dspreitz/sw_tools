/***********************************************************************//**
 * @file		utc_time_of_week.h
 * @brief		UTC time of week for every output sample (analyzer only)
 * @license 		This project is released under the GNU Public License GPL-3.0
 *
 * Each output sample gets  time = local_clock + offset, where local_clock
 * is the steady sample clock (10 ms per sample in the old log format, the
 * IMU record timestamp in the LRSX V2 format) and offset ties it to the GNSS
 * UTC epochs.
 *
 * A GNSS record is logged some time after its fix epoch, with jitter, so
 * the first sample after the record is at  T_fix + latency  (latency >= 0).
 * Hence  offset >= T_fix - local_clock  for every record, and the record
 * with the smallest latency gives the tightest bound:
 *
 *   offset = max over the last WINDOW GNSS epochs of ( T_fix - local_clock )
 *
 * This removes the arrival jitter (the timeline is as smooth as the sample
 * clock) and follows the sample clock drift. Remaining error: the samples
 * are early by the minimum record latency, which cannot be observed here.
 *
 * Output: UTC milliseconds since Sunday 00:00 UTC, 0 .. 604799999;
 * -1 before the first valid GNSS time.
 **************************************************************************/

#ifndef SRC_UTC_TIME_OF_WEEK_H_
#define SRC_UTC_TIME_OF_WEEK_H_

#include <stdint.h>
#include "GNSS.h"

class utc_time_of_week_t
{
public:
  //! a GNSS record has arrived: its epoch is applied at the next sample
  void on_GNSS (const D_GNSS_coordinates_t &c)
  {
    if( (c.sat_fix_type & 0x03) == SAT_FIX_NONE) // time not trustworthy without a fix
      return;
    if( c.month < 1 || c.month > 12 || c.day < 1 || c.day > 31 || c.hour > 23 || c.minute > 59 || c.second > 60)
      return;

    const int64_t days = days_since_1970( 2000 + c.year, c.month, c.day);
    pending_UTC_ms = ((days * 24 + c.hour) * 60 + c.minute) * 60000LL
		     + c.second * 1000LL
		     + (c.nano >= 0 ? c.nano + 500000 : c.nano - 500000) / 1000000; // rounded, nano is signed
    pending = true;
  }

  //! next output sample at the given local clock [ms]: UTC time of week [ms] or -1
  int32_t on_sample (int64_t local_clock_ms)
  {
    if( pending)
      {
	pending = false;
	const int64_t bound = pending_UTC_ms - local_clock_ms;
	if( offset_valid && bound < offset - MAX_BACKWARD_JUMP_MS)
	  used = 0; // GNSS time jumped back (receiver reset ...): forget the old epochs
	bounds[head] = bound;
	head = (head + 1) % WINDOW;
	if( used < WINDOW)
	  ++used;

	offset = bounds[ (head + WINDOW - 1) % WINDOW];
	for( unsigned i = 0; i < used; ++i)
	  if( bounds[i] > offset && is_in_use( i))
	    offset = bounds[i];
	offset_valid = true;
      }

    if( ! offset_valid)
      return -1;

    // 1970-01-04 was a Sunday
    int64_t tow = (local_clock_ms + offset - 3 * DAY_MS) % WEEK_MS;
    if( tow < 0)
      tow += WEEK_MS;
    return (int32_t)tow;
  }

private:
  enum { WINDOW = 100 }; //!< GNSS epochs, 10 s at 10 Hz
  static constexpr int64_t DAY_MS = 86400000LL;
  static constexpr int64_t WEEK_MS = 7 * DAY_MS;
  static constexpr int64_t MAX_BACKWARD_JUMP_MS = 1000;

  //! slot i holds one of the newest 'used' bounds
  bool is_in_use (unsigned i) const
  {
    return (i + WINDOW - head) % WINDOW >= WINDOW - used;
  }

  //! days since 1970-01-01 of a Gregorian date (H. Hinnant's days_from_civil)
  static int64_t days_since_1970 (int y, unsigned m, unsigned d)
  {
    y -= m <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned) (y - era * 400);
    const unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t) doe - 719468;
  }

  int64_t bounds[WINDOW] = { 0 };
  unsigned head = 0;
  unsigned used = 0;
  bool pending = false;
  int64_t pending_UTC_ms = 0;
  bool offset_valid = false;
  int64_t offset = 0;
};

#endif /* SRC_UTC_TIME_OF_WEEK_H_ */
