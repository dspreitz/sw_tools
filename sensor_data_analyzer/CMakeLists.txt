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
    lib/NAV_Algorithms/*.cpp
    lib/Output_Formatter/*.cpp
    lib/Persistent_Data/*.cpp
)

set(SOURCE_FILES
    src/sensor_data_analyzer.cpp

    Interfaces/CAN_socket_driver.cpp
    Interfaces/EEPROM_emulation.cpp
    Interfaces/flexible_log_file_implementation.cpp
    Interfaces/persistent_data_file_emulation.cpp
    Interfaces/TCP_server.cpp

    Communication/CAN_USB_gateway.cpp
    Communication/USB_serial.cpp
)

set(HEADER_FILES
    src/embedded_math.h
    src/embedded_memory.h
    src/mainpage.h
    src/system_configuration.h

    Interfaces/CAN_socket_driver.h
    Interfaces/EEPROM_emulation.h
    Interfaces/flexible_log_file_implementation.h
    Interfaces/mutex_implementation.h
    Interfaces/persistent_data_file_emulation.h
    Interfaces/TCP_server.h

    Communication/USB_serial.h
)

add_executable(larus_emulator
  ${SOURCE_FILES}
  ${HEADER_FILES}
  ${LIB_SOURCE_FILES}
)

target_include_directories(larus_emulator PRIVATE
    src
    Interfaces
    Communication

    lib/ARM_math
    lib/Generic_Algorithms
    lib/NAV_Algorithms
    lib/Output_Formatter
    lib/Persistent_Data
)

# gnu++14 / gnu11 like sw_sensor's release builds, so SIL and firmware compile
# the library as the same language version
set_target_properties(larus_emulator PROPERTIES
  CXX_STANDARD 14 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS ON
  C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS ON)

if (WIN32)
  target_compile_definitions(larus_emulator PRIVATE _USE_MATH_DEFINES)   # necessary under C++17!
endif()

if (${CMAKE_SYSTEM_NAME} STREQUAL "Linux")
  target_compile_definitions(larus_emulator PRIVATE _WITH_USB2CAN)
endif()

if (WIN32)
    get_filename_component(LARUS_DATA_DIR  ${LARUS_PARENT_DIR}/Data  ABSOLUTE)
    configure_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/larus_emulator.vcxproj.user.in
        ${CMAKE_CURRENT_BINARY_DIR}/larus_emulator.vcxproj.user
    )
endif()

if (WIN32)
    target_link_libraries(larus_emulator PRIVATE ws2_32)
endif()

if (NOT MSVC)
    find_package(Threads REQUIRED)
    target_link_libraries(larus_emulator PRIVATE Threads::Threads)
endif()

# Regression test on recorded flights (sw_tools#49). The flight logs are not
# part of the repository; point LARUS_FLIGHT_DATA to the folder that holds
# them. Without it the test is reported as skipped.
#   cmake -S sensor_data_analyzer -B build -DLARUS_FLIGHT_DATA=/path/to/flights
#   cmake --build build && ctest --test-dir build --output-on-failure
enable_testing()
set(LARUS_FLIGHT_DATA "" CACHE PATH "Folder with the flight logs listed in tests/flight_reference.json")
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  foreach(flight flight_01)
    add_test(NAME sil_${flight}
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/flight_regression.py
              --emulator $<TARGET_FILE:larus_emulator> --data "${LARUS_FLIGHT_DATA}" ${flight})
    set_tests_properties(sil_${flight} PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 600)
  endforeach()
endif()
