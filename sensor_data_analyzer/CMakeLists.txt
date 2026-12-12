cmake_minimum_required(VERSION 3.16)
project(sensor_data_analyzer C CXX)

if (NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The algorithm library (submodule "lib") is compiled directly into the
# executable, using the same source directories as the Eclipse project.
# Globbing keeps this list in sync with the library.
file(GLOB LIB_SOURCE_FILES CONFIGURE_DEPENDS
    lib/ARM_math/*.c
    lib/Generic_Algorithms/*.cpp
    lib/INSLIB/*.c
    lib/NAV_Algorithms/*.cpp
    lib/Output_Formatter/*.cpp
    lib/Persistent_Data/*.cpp
)
# CAN output is not used by the analyzer, and it needs a CAN_send() driver
list(FILTER LIB_SOURCE_FILES EXCLUDE REGEX "/lib/Output_Formatter/CAN_output\\.cpp$")

set(SOURCE_FILES
    src/sensor_data_analyzer.cpp
    src/print_debug_information.cpp

    Interfaces/EEPROM_emulation.cpp
    Interfaces/flexible_log_file_implementation.cpp
    Interfaces/persistent_data_file_emulation.cpp
)

set(HEADER_FILES
    src/embedded_math.h
    src/embedded_memory.h
    src/mainpage.h
    src/system_configuration.h
    src/takeoff_finder.h
    src/utc_time_of_week.h

    Interfaces/EEPROM_emulation.h
    Interfaces/flexible_log_file_implementation.h
    Interfaces/mutex_implementation.h
    Interfaces/persistent_data_file_emulation.h
)

add_executable(larus_emulator
  ${SOURCE_FILES}
  ${HEADER_FILES}
  ${LIB_SOURCE_FILES}
)

target_include_directories(larus_emulator PRIVATE
    src
    Interfaces

    lib/ARM_math
    lib/Generic_Algorithms
    lib/NAV_Algorithms
    lib/Output_Formatter
    lib/Persistent_Data
    lib/INSLIB # last: its ahrs.h must not shadow NAV_Algorithms/AHRS.h on case-insensitive file systems
)

# gnu++14 / gnu11 like sw_sensor's release builds, so SIL and firmware compile
# the library as the same language version
set_target_properties(larus_emulator PROPERTIES
  CXX_STANDARD 14 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS ON
  C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS ON)

# the software CRC32 also on ARM hosts (the firmware uses the STM32 CRC unit)
target_compile_definitions(larus_emulator PRIVATE CRC32_SOFTWARE)

# Parquet output (EXPORT_PARQUET_FILE in src/system_configuration.h).
# Arrow requires C++20, so the exporter is a separate target and the
# algorithm library above stays at the firmware's language version.
# parquet_export.h is free of Arrow headers on purpose.
find_package(Arrow REQUIRED)
find_package(Parquet REQUIRED)

add_library(parquet_export STATIC src/parquet_export.cpp src/parquet_export.h)
target_include_directories(parquet_export PRIVATE src lib/parquet)
set_target_properties(parquet_export PROPERTIES
  CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS ON)
if (TARGET Parquet::parquet_shared)
  target_link_libraries(parquet_export PRIVATE Parquet::parquet_shared Arrow::arrow_shared)
else()
  target_link_libraries(parquet_export PRIVATE Parquet::parquet_static Arrow::arrow_static)
endif()

target_link_libraries(larus_emulator PRIVATE parquet_export)

if (WIN32)
  target_compile_definitions(larus_emulator PRIVATE _USE_MATH_DEFINES)   # necessary under C++17!
endif()

if (WIN32)
    get_filename_component(LARUS_DATA_DIR  ${LARUS_PARENT_DIR}/Data  ABSOLUTE)
    configure_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/larus_emulator.vcxproj.user.in
        ${CMAKE_CURRENT_BINARY_DIR}/larus_emulator.vcxproj.user
    )
endif()

if (NOT MSVC)
    find_package(Threads REQUIRED)
    target_link_libraries(larus_emulator PRIVATE Threads::Threads)
endif()
