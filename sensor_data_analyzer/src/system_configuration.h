/***********************************************************************//**
 * @file    		system_configuration.h
 * @brief   		collection of system tuning parameters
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

#ifndef SRC_SYSTEM_CONFIGURATION_H_
#define SRC_SYSTEM_CONFIGURATION_H_

#define GIT_TAG_DEC 0x12345678 // dummy

#define UNIX 1   // Indicates to the lib that running on Unix/Windows but not on stm32

#define DEVELOPMENT_ADDITIONS	1
#define EEPROM_WRITES_LOGGED	1
#define DISABLE_SAT_COMPASS	0
#define PRINT_3D_MAG_PARAMETERS	1

#define INJECT_EXTERNAL_WIND	0

#define INS_VEL_2ND_AHRS	1 // second AHRS = INSLIB ins_vel Kalman filter
#define INS_VEL_MAIN_AHRS	1 // ... and swapped with the first one
#ifndef BLIND_2ND_AHRS
#define BLIND_2ND_AHRS		1 // AHRS_type runs GNSS-free (update_blind) and feeds the pressure vario
#endif

#ifndef UNCOMPENSATED_VARIO_FROM_INS_VEL
#define UNCOMPENSATED_VARIO_FROM_INS_VEL 0  // 1: vertical speed and net vertical acceleration from ins_vel instead of KalmanVario_GNSS (tested: worse)
#endif

#define KALMAN_VARIO_UDU	1 // run KalmanVario_UDU_t (time-varying gain, INSLIB UDU) next to KalmanVario_GNSS, comparison only

#define EXPORT_PARQUET_FILE	1 // write <infile>.parquet, needs -larrow -lparquet

// pre-processing: find the takeoff, write .parquet output from this time before it
// (processing always starts at the file start); 0: write all samples
#define OUTPUT_START_BEFORE_TAKEOFF_S	120

#define ASSERT  assert     //ASSERT is available in the sensor firmware.  assert in the C++ analyser environment.

#endif /* SRC_SYSTEM_CONFIGURATION_H_ */
