# MPU6050APP

Independent MPU6050 six-axis real-time inertial navigation reference implementation.

## Algorithm

15D_ALL_LIVE: 15-state error-state Kalman filter (ESKF), SHOE stationary detector, ZUPT, ZARU and gravity observations, fixed base process-noise model. No RTS, future samples, or historical trajectory rewriting.

- [Development specification (Chinese)](DEVELOPMENT.md)
- [C++17 / Eigen navigation core](core/nav_core.h)
- [CMake](CMakeLists.txt)
- [CSV replay harness](tools/replay.cpp)
- [Python comparison reference](reference/run.py)

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

Eigen3 >= 3.3 is required. This repository contains the reference algorithm and development specification, not a completed Qt application. The developer should implement the Qt6 application and serial interface in a separate new project using the core as-is.

The original device CSV recordings and frozen per-frame comparison outputs are not published. Supply them locally if reproducing the original rectangle benchmark; the numeric calibration constants in the reference are for that benchmark only, not a default for live devices. The replay harness expects a CSV with ts_us, ax, ay, az, gx, gy, gz and optionally flags (zero for the reference harness).

The previously reported numerical agreement between C++ and Python is implementation agreement, not physical positioning accuracy. Real-time drift and position corrections remain; the hardware and GUI integration still need verification.

All source text is UTF-8.
