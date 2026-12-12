/***********************************************************************//**
 * @file		parquet_export.h
 * @brief		Stream the analyzer output records into a Parquet file
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef SRC_PARQUET_EXPORT_H_
#define SRC_PARQUET_EXPORT_H_

#include <cstddef>
#include <memory>

// Column layout: .f124 (lib/parquet/larus_parquet_schema.h),
// optionally followed by the injected external wind (north, east),
// followed by time_ms (int32, UTC time of week, see utc_time_of_week.h).
//
// No Arrow headers here on purpose: persistent_data.h does "#define READ true",
// which breaks arrow::io::FileMode::READ in any translation unit including both.
class parquet_export_t
{
public:
  parquet_export_t ();
  ~parquet_export_t ();

  bool open (const char *path, bool with_external_wind);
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
