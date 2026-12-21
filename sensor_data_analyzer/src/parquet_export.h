/***********************************************************************//**
 * @file		parquet_export.h
 * @brief		Stream the analyzer output records into a Parquet file
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef SRC_PARQUET_EXPORT_H_
#define SRC_PARQUET_EXPORT_H_

#include <cstddef>
#include <memory>

// Column layout: DataAnalyzer() (lib/parquet/larus_parquet_schema.h, = the present state_vector_t),
// followed by speed compensation type 4, the ins_vel uncompensated vario
// the vertical speed compensator wind, the experimental netto vario
// the unfiltered pressure vario and the old-fashioned pure pressure vario,
// the GNSS vario's acceleration correction and the GNSS + INS fused MSL altitude
// (not in state_vector_t),
// followed by time_ms (int32, UTC time of week, see utc_time_of_week.h).
//
// No Arrow headers here on purpose: persistent_data.h does "#define READ true",
// which breaks arrow::io::FileMode::READ in any translation unit including both.
class parquet_export_t
{
public:
  parquet_export_t ();
  ~parquet_export_t ();

  bool open (const char *path);
  // record: packed binary record, must be exactly record_size() bytes
  bool append (const void *record, size_t size_bytes);
  bool close ();

  bool is_open () const;
  size_t record_size () const;

private:
  struct implementation;
  std::unique_ptr<implementation> impl;
};

#endif /* SRC_PARQUET_EXPORT_H_ */
