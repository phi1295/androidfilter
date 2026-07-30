# Native core tests

`kalman_core_test.cpp` exercises every part of the filter that has no
Android/NDK/JNI dependency -- the Kalman filter, attitude estimator, geo
utilities, PDR/Weinberg model, magnetometer calibrator, gait heading
estimator, stride calibrator, step detector, and data logger -- so it builds
with any C++17 desktop compiler. Run it from this directory's parent
(`app/src/main/cpp`):

```sh
g++ -std=c++17 -O2 -Wall -Wextra \
  tests/kalman_core_test.cpp \
  kalman_filter.cpp attitude_estimator.cpp geo_utils.cpp pdr_utils.cpp \
  magnetometer_calibrator.cpp heading_estimator.cpp data_logger.cpp \
  stride_calibrator.cpp step_detector.cpp device_heading_offset.cpp \
  -o /tmp/kalman_core_test
/tmp/kalman_core_test
```

Run this after any change to those files, before rebuilding the full Android
app -- it's much faster than round-tripping through Gradle/CMake/an
emulator.

Not wired into the Gradle/CMake build; it's a standalone developer check.
