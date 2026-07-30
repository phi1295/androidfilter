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

## Replaying a logged session

`replay_session.cpp` drives the same filter classes over a recorded session
directory (the CSVs the in-app logger writes), so a change can be measured
against real walking instead of a synthetic signal:

```sh
g++ -std=c++17 -O2 -Wall -Wextra \
  tests/replay_session.cpp \
  kalman_filter.cpp attitude_estimator.cpp geo_utils.cpp pdr_utils.cpp \
  heading_estimator.cpp stride_calibrator.cpp step_detector.cpp \
  device_heading_offset.cpp \
  -o /tmp/replay
/tmp/replay path/to/session_20260730_163830 > track.csv
```

It needs `accelerometer.csv` and `gps_fix.csv` at minimum; `rotation_vector.csv`
and `step_detector.csv` are used when present. The track goes to stdout, a
one-line summary (fixes accepted, steps that drove PDR, ZUPT count) to stderr.

The orchestration **mirrors** `SensorEngine` rather than sharing code with it --
that loop is bound to the NDK sensor queue and cannot be linked on a desktop,
and the constants are duplicated for the same reason. A replay result is
therefore evidence about the filter, not proof about the shipped app, and the
two can drift apart. Check the constants against `sensor_engine.cpp` when a
replay result disagrees with what a device produced.
