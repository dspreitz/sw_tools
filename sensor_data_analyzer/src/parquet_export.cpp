/***********************************************************************//**
 * @file		parquet_export.cpp
 * @brief		Stream the analyzer output records into a Parquet file
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#include <system_configuration.h>

#if EXPORT_PARQUET_FILE

#include "parquet_export.h"

#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include <arrow/io/file.h>
#include <parquet/api/writer.h>

#include "../lib/parquet/larus_parquet_schema.h"

namespace
{

const larus::FieldList&
external_wind_fields ()
{
  static const larus::FieldList v =
    {
      { "external_wind_north", larus::DType::f4, "injected external wind north" },
      { "external_wind_east", larus::DType::f4, "injected external wind east" },
    };
  return v;
}

const larus::FieldList&
variometer_fields ()
{
  static const larus::FieldList v =
    {
      { "dev_speed_comp_4", larus::DType::f4, "speed compensation type 4: projected along the heading" },
      { "dev_speed_comp_5", larus::DType::f4, "speed compensation type 5: ins_vel velocity and acceleration" },
      { "vario_uncompensated_ins", larus::DType::f4, "uncompensated variometer from the ins_vel vertical velocity" },
      { "dev_vario_wind_down", larus::DType::f4, "speed compensator wind (circle average when circling) down" },
      { "netto_vario_kinematic", larus::DType::f4, "experimental netto vario: vertical air velocity (TAS, attitude, learned alpha) - vertical ground velocity" },
      { "netto_reference", larus::DType::f4, "TE vario (uncompensated + speed compensation) - polar sink" },
      { "dev_alpha_eff", larus::DType::f4, "learned angle of attack + mounting angle, rad" },
      { "vario_pressure_unfiltered", larus::DType::f4, "pressure vario before the Vario_P_TC filter" },
      { "vario_pressure_pure", larus::DType::f4, "old-fashioned pure pressure vario d/dt( h_pressure + TAS^2/2g), pt2 filter t63 = 2 s" },
      { "vario_pressure_pure_unfiltered", larus::DType::f4, "old-fashioned pure pressure vario before the filter" },
      { "vario_uncompensated_udu", larus::DType::f4, "uncompensated variometer from KalmanVario_UDU (time-varying gain, GNSS delay compensated), 0 if not running" },
      { "dev_udu_acc_correction", larus::DType::f4, "KalmanVario_UDU correction of the vertical acceleration (bias, attitude error), m/s^2 down" },
      { "vario_udu", larus::DType::f4, "TEK variometer from KalmanVario_UDU: same speed compensation and pressure-vario fallback as vario, VARIO_TC filtered, 0 if not running" },
      { "gnss_ins_altitude_msl", larus::DType::f4, "GNSS + INS fused altitude MSL from KalmanVario_GNSS (GNSS MSL altitude, vertical INS acceleration), m, up positive" },
    };
  return v;
}

const larus::FieldList&
time_fields ()
{
  static const larus::FieldList v =
    {
      { "time_ms", larus::DType::i4, "UTC time of week ms (since Sunday 00:00 UTC), -1 before the first GNSS time" },
    };
  return v;
}

template<typename T>
  T
  load (const uint8_t *p)
  {
    T v;
    std::memcpy (&v, p, sizeof(T));
    return v;
  }

constexpr size_t ROWS_PER_GROUP = 64 * 1024;

} // namespace

struct parquet_export_t::implementation
{
  std::string path;
  larus::FieldList fields;
  std::vector<size_t> offset; // byte offset of each column inside one record
  size_t record_size = 0;
  size_t rows_written = 0;
  std::vector<uint8_t> pending; // packed records not yet in a row group

  std::shared_ptr<arrow::io::FileOutputStream> sink;
  std::unique_ptr<parquet::ParquetFileWriter> writer;

  void
  flush ()
  {
    const size_t n = pending.size () / record_size;
    if (n == 0)
      return;

    parquet::RowGroupWriter *row_group = writer->AppendRowGroup ();
    std::vector<float> f4;
    std::vector<double> f8;
    std::vector<int32_t> i32;

    for (size_t c = 0; c < fields.size (); ++c)
      {
	const uint8_t *base = pending.data () + offset[c];
	parquet::ColumnWriter *column = row_group->NextColumn ();

	switch (fields[c].type)
	  {
	  case larus::DType::f4:
	    f4.resize (n);
	    for (size_t r = 0; r < n; ++r)
	      f4[r] = load<float> (base + r * record_size);
	    static_cast<parquet::FloatWriter*> (column)->WriteBatch (n, nullptr, nullptr, f4.data ());
	    break;
	  case larus::DType::f8:
	    f8.resize (n);
	    for (size_t r = 0; r < n; ++r)
	      f8[r] = load<double> (base + r * record_size);
	    static_cast<parquet::DoubleWriter*> (column)->WriteBatch (n, nullptr, nullptr, f8.data ());
	    break;
	  default: // all integer types are stored as INT32
	    i32.resize (n);
	    for (size_t r = 0; r < n; ++r)
	      {
		const uint8_t *p = base + r * record_size;
		switch (fields[c].type)
		  {
		  case larus::DType::u1: i32[r] = load<uint8_t> (p); break;
		  case larus::DType::u2: i32[r] = load<uint16_t> (p); break;
		  case larus::DType::i2: i32[r] = load<int16_t> (p); break;
		  case larus::DType::i4: i32[r] = load<int32_t> (p); break;
		  // UINT32 keeps its 32 bits in an INT32 column (logical type Int(32, unsigned))
		  case larus::DType::u4: i32[r] = static_cast<int32_t> (load<uint32_t> (p)); break;
		  default: break;
		  }
	      }
	    static_cast<parquet::Int32Writer*> (column)->WriteBatch (n, nullptr, nullptr, i32.data ());
	    break;
	  }
      }
    rows_written += n;
    pending.clear ();
  }

  void
  abandon (const std::exception &e)
  {
    std::cerr << "Parquet export to " << path << " failed: " << e.what () << "\n";
    writer.reset ();
    if (sink)
      (void) sink->Close ();
    sink.reset ();
    pending.clear ();
  }
};

parquet_export_t::parquet_export_t () :
    impl (new implementation)
{
}

parquet_export_t::~parquet_export_t ()
{
  close ();
}

bool
parquet_export_t::open (const char *path, bool with_external_wind)
{
  close ();
  implementation &d = *impl;
  d.path = path;
  d.rows_written = 0;
  try
    {
      std::string format = ".f124";
      d.fields = larus::DataF124 ();
      if (with_external_wind)
	{
	  d.fields = d.fields + external_wind_fields ();
	  format += "+external_wind";
	}
      d.fields = d.fields + variometer_fields ();
      format += "+variometer";
      d.fields = d.fields + time_fields ();
      format += "+time_ms";

      d.offset.resize (d.fields.size ());
      size_t o = 0;
      for (size_t i = 0; i < d.fields.size (); ++i)
	{
	  d.offset[i] = o;
	  o += larus::ByteSize (d.fields[i].type);
	}
      d.record_size = o;

      auto schema = larus::MakeSchema (d.fields);
      auto properties = parquet::WriterProperties::Builder ().compression (
	  parquet::Compression::SNAPPY)->build ();
      auto metadata = larus::MakeDescriptionMetadata (d.fields, format);

      PARQUET_ASSIGN_OR_THROW(d.sink, arrow::io::FileOutputStream::Open (d.path));
      d.writer = parquet::ParquetFileWriter::Open (d.sink, schema, properties, metadata);
      d.pending.reserve (ROWS_PER_GROUP * d.record_size);
    }
  catch (const std::exception &e)
    {
      d.abandon (e);
      return false;
    }
  return true;
}

bool
parquet_export_t::append (const void *record, size_t size_bytes)
{
  implementation &d = *impl;
  if (not d.writer)
    return false;

  if (size_bytes != d.record_size)
    {
      std::cerr << "Parquet export: record size " << size_bytes
	  << " != expected " << d.record_size << "\n";
      return false;
    }

  const uint8_t *p = static_cast<const uint8_t*> (record);
  d.pending.insert (d.pending.end (), p, p + size_bytes);

  if (d.pending.size () >= ROWS_PER_GROUP * d.record_size)
    {
      try
	{
	  d.flush ();
	}
      catch (const std::exception &e)
	{
	  d.abandon (e);
	  return false;
	}
    }
  return true;
}

bool
parquet_export_t::close ()
{
  implementation &d = *impl;
  if (not d.writer)
    return false;
  try
    {
      d.flush ();
      d.writer->Close ();
      d.writer.reset ();
      PARQUET_THROW_NOT_OK(d.sink->Close ());
      d.sink.reset ();
    }
  catch (const std::exception &e)
    {
      d.abandon (e);
      return false;
    }
  std::cout << "Parquet: " << d.rows_written << " rows x " << d.fields.size ()
      << " columns written to " << d.path << "\n";
  return true;
}

bool
parquet_export_t::is_open () const
{
  return impl->writer != nullptr;
}

size_t
parquet_export_t::record_size () const
{
  return impl->record_size;
}

#endif // EXPORT_PARQUET_FILE
