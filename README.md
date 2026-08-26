# DiverMaster Control

A native C++/Qt application for **real-time 3D visualization of multibeam imaging sonar data** for underwater diving operations.

A *divemaster* on the surface loads or streams sonar frames, tunes the visualization, and the resulting OpenGL view is mirrored to a second display worn/carried by the diver underwater. Raw polar sonar images are dewarped, converted into an accumulated 3D point cloud, and rendered on the GPU while a live IMU feed drives the camera orientation.

> This was my **thesis project (szakdolgozat)**. The accompanying written thesis and its figures are not tracked in this repository.

---

## What it does

The processing chain runs in five layers, from sensor input to rendered frame:

1. **Acquisition** — sonar image sequences (`frame_XXXX.jpg`) plus a per-frame 4×4 pose matrix (`trajectory.txt`); IMU accelerometer/gyroscope samples arrive as UDP datagrams.
2. **Dewarping** — the polar sonar image (azimuth θ, range r) is remapped to Cartesian space with OpenCV `remap` and bilinear interpolation. Defaults: 120° field of view, 200 px / 3 m scale. Runs in the background via `QtConcurrent` so the UI never blocks.
3. **Feature extraction** — intensity thresholding (default 80/255) turns the dewarped image into 3D points at true metric positions, discarding water-column reverberation and multipath noise.
4. **Accumulation** — points from successive frames are transformed by their pose into a common world frame, deduplicated through a voxel-occupancy hash, and pruned to a rolling frame-history window (default 50 frames).
5. **Rendering** — the accumulated cloud is drawn either as legacy `GL_POINTS` or as instanced 3D cubes with Phong-style lighting via GLSL shaders and `glDrawElementsInstanced`.

## Features

- **Two render modes** — *Points* (fast, dense surfaces) and *Cubes* (instanced, high per-detection visibility), switchable at runtime.
- **Two camera modes** — *Orbit Object* (third person, the IMU rotates the camera around the scene) and *Look Around* (first person, the IMU rotates the view from the origin).
- **Live IMU orientation** — accelerometer/gyroscope samples over UDP on port `9999`, fused by a Madgwick AHRS filter into a camera quaternion.
- **Dual-display output** — a detachable second `SonarView` window for the diver's screen, sharing the same point-cloud data and reacting instantly to every control change.
- **Runtime tuning** — brightness/intensity threshold, frame-history length, object scale (5–100 mm), point-cloud toggle, playback and frame scrubbing.
- **PCL export** — optional conversion to a PCL cloud, voxel-grid filtering, and PLY export.

## Requirements

| Dependency | Notes |
|---|---|
| Qt | 5.15 or 6.x (`core gui widgets network concurrent` + `opengl` / `openglwidgets`) |
| OpenCV | 4.x — `core`, `imgproc`, `imgcodecs`, `highgui` |
| PCL + Eigen | PCL 1.11+ — `common`, `io`, `filters`, `io_ply` |
| Compiler | MSVC, C++17 |
| GPU | OpenGL 3.3+ for instanced rendering (a 2.1 compatibility context is requested for the legacy path) |

The project file assumes a [vcpkg](https://vcpkg.io) layout at `C:/vcpkg/installed/x64-windows`. Override `OPENCV_DIR` / `PCL_DIR` in [divermaster_control.pro](divermaster_control.pro) if your root differs.

## Building

```bash
vcpkg install opencv4:x64-windows pcl:x64-windows

# Then open divermaster_control.pro in Qt Creator and build,
# or from a Qt-enabled shell:
qmake divermaster_control.pro
nmake            # or jom / mingw32-make
```

The shaders in [shaders/](shaders/) are loaded from disk at runtime and must sit next to the executable. After a build, run:

```bat
copy_shaders.bat
```

(adjust `BUILD_DIR` inside the script to match your kit — it defaults to the MSVC2019 debug path).

## Usage

1. Launch the application.
2. **Select Directory** — choose a recording folder containing `frame_XXXX.jpg` files and a `trajectory.txt` with one row of 16 floats (a row-major 4×4 pose matrix) per frame.
3. **Play/Pause** or drag the frame slider to step through the sequence.
4. Toggle **PointCloud** to switch from the flat dewarped view to the accumulated 3D cloud.
5. Open the settings row to pick the render mode, camera mode, brightness threshold, frame history and object scale.
6. **Toggle External Window** to open the diver's mirrored view on a second monitor.
7. IMU orientation is picked up automatically from UDP port `9999` — no configuration needed if the sensor is on the network.

## Source layout

| File | Responsibility |
|---|---|
| [main.cpp](main.cpp) | Entry point; requests an OpenGL compatibility surface format |
| [mainwindow.cpp](mainwindow.cpp) / [mainwindow.h](mainwindow.h) | UI wiring, sequence + trajectory loading, playback timer, IMU fusion |
| [sonarview.cpp](sonarview.cpp) / [sonarview.h](sonarview.h) | `QOpenGLWidget` — dewarping, point-cloud building, both render paths |
| [pointcloud_builder.h](pointcloud_builder.h) | Image → 3D point conversion and pose transforms |
| [pcl_pointcloud.cpp](pcl_pointcloud.cpp) / [pcl_pointcloud.h](pcl_pointcloud.h) | PCL interop: conversion, voxel filtering, PLY writing |
| [geometry_generator.h](geometry_generator.h) | Header-only cube/sphere mesh generation for instancing |
| [imu_udp.cpp](imu_udp.cpp) / [imu_udp.h](imu_udp.h) | UDP receiver and parser for accelerometer/gyroscope samples |
| [imu_filter.h](imu_filter.h) | Madgwick AHRS filter |
| [shaders/](shaders/) | GLSL vertex/fragment shaders for instanced cube rendering |

## Field validation

The system was tested with a **Sonoptix Echo** multibeam imaging sonar in a lake, using a submerged car as the target. The car offered distinct geometry with varying acoustic return strength — a vertical wall, a protruding door, and the horizontal lake bed — which validated the full pipeline end to end. In the 2D dewarped image depth stays implicit; in the 3D point cloud the door becomes a dense cluster clearly protruding from the wall, and rotating the camera resolves the structure that a flat sonar display leaves ambiguous.

## Notes

- Recordings, thesis documents and build output are deliberately untracked — see [.gitignore](.gitignore).
- Recording ranges vary between sessions (200 px ≈ 3 m), but each individual recording uses a single, constant range setting.

## Author

Bácsi Máté — thesis project.
