cmake_minimum_required(VERSION 3.22.1)
project(androidfilter)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Core filter math (Kalman filter, attitude estimator, geo utilities) has no
# Android/JNI dependency, so it can also be compiled and unit-tested
# standalone on a desktop toolchain -- see cpp/tests/README.md.
add_library(filter_core STATIC
    linear_algebra.h
    kalman_filter.h
    kalman_filter.cpp
    attitude_estimator.h
    attitude_estimator.cpp
    geo_utils.h
    geo_utils.cpp
    pdr_utils.h
    pdr_utils.cpp
    magnetometer_calibrator.h
    magnetometer_calibrator.cpp
    heading_estimator.h
    heading_estimator.cpp
    data_logger.h
    data_logger.cpp
    stride_calibrator.h
    stride_calibrator.cpp
    step_detector.h
    step_detector.cpp
    device_heading_offset.h
    device_heading_offset.cpp
)
target_include_directories(filter_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(filter_core PRIVATE -O3 -Wall -Wextra)

add_library(androidfilter SHARED
    jni_bridge.cpp
    sensor_engine.h
    sensor_engine.cpp
    realtime_thread.h
    realtime_thread.cpp
)
target_compile_options(androidfilter PRIVATE -O3 -Wall -Wextra)
# Explicit belt-and-suspenders for the 16 KB page size requirement (see the
# ndkVersion comment in app/build.gradle.kts) -- forces this library's ELF
# LOAD segments to 16 KB alignment even if a future toolchain change or an
# older NDK on someone's machine doesn't default to it.
target_link_options(androidfilter PRIVATE "-Wl,-z,max-page-size=16384")

find_library(log-lib log)
find_library(android-lib android)

target_link_libraries(androidfilter
    filter_core
    ${log-lib}
    ${android-lib}
)
