cmake_minimum_required(VERSION 3.12)
project(PalmTrimmerFirmwareCore LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(palm_core
    lib/PalmCore/src/SensorCalibration.cpp
    lib/PalmCore/src/ControlLogger.cpp)
target_include_directories(palm_core PUBLIC lib/PalmCore/src)
if(MSVC)
    target_compile_options(palm_core PRIVATE /W4)
else()
    target_compile_options(palm_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

enable_testing()
add_executable(test_sensor_calibration desktop_tests/test_sensor_calibration.cpp)
target_link_libraries(test_sensor_calibration PRIVATE palm_core)
add_test(NAME SCRUM_10_calibration COMMAND test_sensor_calibration)

add_executable(test_control_logger desktop_tests/test_control_logger.cpp)
target_link_libraries(test_control_logger PRIVATE palm_core)
add_test(NAME SCRUM_13_logging COMMAND test_control_logger)

add_executable(palm_demo examples/demo.cpp)
target_link_libraries(palm_demo PRIVATE palm_core)
