# convert_f37_to_lrsx
Converts a legacy Larus flight log `foo.f37` into `foo.lrsx` in the current flexible file format
(format version 2, as written by the present firmware), to be processed by the sensor_data_analyzer:

    convert_f37_to_lrsx path/foo.f37

Records written: FILE_FORMAT_VERSION, LARUS_DESCRIPTION (firmware version, hardware ID and flash SHA256
from `foo.EEPROM`), EEPROM_FILE, SENSOR_STATUS, then IMU_DATA, PRESSURE_DATA, SUPPLEMENTARY_DATA every 10 ms
and GNSS_ACC + GNSS_DATA / D_GNSS_DATA per GNSS epoch. The f37 data carry no time stamps: IMU and pressure
records get a 10 ms clock, GNSS_ACC is zero (= not reported).

Only the flight is converted: data earlier than 3 minutes before the takeoff and later than 3 minutes after
the landing are dropped. Takeoff and landing are the start of the first and the end of the last period in
which the GNSS ground speed stays above 15 m/s with a sat fix for 10 s (the analyzer's takeoff criterion).
Several flights in one log are kept together with the ground time in between. If no flight is found, or with

    convert_f37_to_lrsx -a path/foo.f37

all data are kept.

Configuration, first found wins (all in the folder of the f37 file, nothing is written there):
1. `configuration_data_file.dat` (binary EEPROM image)
2. `config.EEPROM` (manual override for all logs of the folder)
3. `foo.EEPROM`, written by the firmware together with the log
4. `foo.f50.EEPROM` (name used by the 2022 firmware)

## *.lrsx logs (format version 1 or 2)

    convert_f37_to_lrsx path/foo.lrsx

writes `foo_v2.lrsx` in the present format (version 2), trimmed to the flight as above. Records are verified
and the format is detected as in the sensor_data_analyzer; records with a wrong CRC and zero-size headers are
dropped. Version 1 records are rewritten as the present firmware writes them:
- BASIC_SENSOR_DATA -> IMU_DATA, PRESSURE_DATA, SUPPLEMENTARY_DATA with a 10 ms clock
- MAGNETOMETER_DATA without and FLIGHT_EVENT without time stamp get the time of the last IMU sample
- GNSS_DATA / D_GNSS_DATA get a zero GNSS_ACC record (= not reported) if the log has none

Configuration and state records (LARUS_DESCRIPTION, EEPROM_FILE(_RECORD), SENSOR_STATUS, MEMORY_STATUS) are
kept also before the cut, all other records are copied unchanged. Logs without LARUS_DESCRIPTION or EEPROM
configuration (older firmware) get them from `foo.EEPROM` / `config.EEPROM` as for f37 logs.
A version 2 file that already is in the present format is reproduced byte by byte (with `-a`).

## *.f50 logs (firmware 0.0.1, 2022)

    convert_f37_to_lrsx path/foo.f50

The f50 record is the f37 record plus a low-cost IMU, a second absolute pressure sensor (with temperature)
and ambient air data (OAT, humidity): 26 measurement words + the same 24 GNSS words. Only the f37 fields
are converted. GNSS ran at 5 Hz in these logs.

The 2022 `*.EEPROM` text differs from the present one:
- header: firmware tag and `UNIQUE_ID[0]` as plain lines (no `Fw = ` / `Hw = `), read into LARUS_DESCRIPTION
- `SensTilt_Nick` instead of `SensTilt_Pitch` (also accepted for f37 logs of firmware 0.2.x)
- angles in radians and time constants as filter coefficients f / fs (e.g. `Vario_TC = 4.577637e-3`).
  A `Vario_TC` below 0.1 identifies these units: the angles are taken as they are, the four time constants
  are replaced by the present defaults (2 s, 30 s, 5 s, 30 s). Hand-edited files with degrees and seconds
  (`Vario_TC` >= 0.1) are read as usual.
- magnetometer calibration and declination entries no longer exist and are ignored.

# Sensor Data Analyzer (original description)
Software-In-The-Loop Simulator for the Larus Glider Flight Sensor

* Eclipse CDT project for a headless program to **replay or process flight sensor data**

* The output can be either a binary file containing float32_t binary data (raw measurements plus derived data)

* The program can also be used to **feed data in real-time to a XCsoar instance** on the PC or over the netword (Port 8880 TCP) in **OpenVario NMEA** format.
* Optionally **CAN data** can be tunneled through a USART gateway (on /dev/ttyUSB0) to feed an external display. We use a modified AD57 from Air-Avionics.
* On Linux generic CAN output to the can0 network interface is also supported. Configure the CAN interface with:  

      sudo ip link set can0 up type can bitrate 1000000
      sudo ifconfig can0 txqueuelen 1000
 
This software needs a subproject [lib](https://github.com/larus-breeze/sw_algorithms_lib) that contains the **Larus** flight-computer algorithms to be SIL-tested using this software.

A Doxygen-generated documentation can be found [here](https://schaefer.eit.h-da.de/Larus_SIL/).

### How to use it: 
Import the project including the lib subproject using **Eclipse CDT** on a Linux machine, compile/link and run.

Or: Clone repository including the submodules using the **command line**: 

**Step one:** Get the files for the project including the "lib"-subproject:

      git clone --recurse-submodules https://github.com/larus-breeze/sw_tools
    
**Step two:** Within an empty workspace in eclipse do:
 
      File/Import_General/Existing Projects into Workspace

to set up your workspace with the Eclipse project for the Software in the loop SIL system.
The root within Eclipse shall point to the directory "sensor_data_analyzer".
"Search for nested projects" must be activated to resolve the library subproject.
After that you will be able to say "build all" to compile and link the project.


The program needs a **pair of files**  foo.f37 (or legacy .f50) and (same name) foo.EEPROM

The *.f37 file contains recorded flight data from the IMU, the pitot and static sensor and the (D-)GNSS
in binary float32_t format, recorded with 100Hz.

The EEPROM-file contains data describing the airplane and sensor, especially the rotation-angles
to rotate the sensor coordinate system into the airframe's coordinates.

Sample flight data can be found [here](https://schaefer.eit.h-da.de/Larus_SIL_testdata/)

**Usage** for an offline run to test the algorithms: 

    sensor_data_analyzer my_data_file.f37

**Usage** for a real- time run to provide data for XCsoar on the PC or a smartphone: 

    sensor_data_analyzer my_data_file.f37 3600
    
The "3600" - argument means: Go for real-time processing, skip the first flight hour and provide the output to a TCP-server on port 8880 on your PC.
  
The Doxygen-generated documentation of the simulator can be found [here](https://schaefer.eit.h-da.de/Larus_SIL/)


### How to use on Windows
- w64devkit recommended for compiling within Eclipse
- The MiniGW linker requires to link this lib  -lws2_32  
- In system_configuration.h  set #define _WIN32 1 

## Links
Supported binary data formats are defined here: [Formats](../analysis/dataformats.py)

The software is licensed under the GNU Public License V3.
