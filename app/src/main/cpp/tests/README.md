# Native core tests

`kalman_core_test.cpp` exercises the Kalman filter, attitude estimator, and
geo utilities directly with no Android/NDK/JNI dependency, so it builds with
any C++17 desktop compiler:

```sh
g++ -std=c++17 -O2 -Wall -Wextra \
  tests/kalman_core_test.cpp ../kalman_filter.cpp ../attitude_estimator.cpp ../geo_utils.cpp \
  -o /tmp/kalman_core_test
/tmp/kalman_core_test
```

Run this after any change to `kalman_filter.*`, `attitude_estimator.*`, or
`geo_utils.*`, before rebuilding the full Android app -- it's much faster
than round-tripping through Gradle/CMake/an emulator.

Not wired into the Gradle/CMake build; it's a standalone developer check.
