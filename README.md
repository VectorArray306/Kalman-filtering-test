# Sensor fusion position tracker

This project estimates the 2D position, speed, and heading of a moving vehicle or person by combining motion sensor data with GPS measurements. It is written in C++17 and includes a Python script to plot the resulting paths.

## How the system works

GPS gives a direct position reading, but it updates slowly and can jump around by several meters. Motion sensors (accelerometers and gyroscopes, together called an IMU) update quickly and smoothly, but small errors add up over time if you rely on them alone.

This program uses an Extended Kalman Filter (EKF), a standard math method for blending two imperfect data sources. At each time step, the filter does two things:

1. **Predict:** It uses the latest acceleration and turning rate to estimate where the object moved since the last step.
2. **Update:** Whenever a GPS reading arrives, it pulls the estimate toward the GPS position, balancing how much it trusts the prediction against how noisy the GPS is.

The program also computes a motion-sensor-only path alongside the filtered path so you can compare the two against the reference trajectory.

## Project layout

- `src/ekf.cpp`, `include/ekf.hpp`: The 2D position filter.
- `src/KITTI_parser.cpp`, `include/KITTI_parser.hpp`: Reads KITTI OXTS driving logs and converts latitude and longitude into local East and North meters.
- `src/phone_gps.cpp`, `include/phone_gps.hpp`: Reads phone GPS exports recorded with the Phyphox app.
- `src/main.cpp`: Loads the chosen dataset, runs the filter, and writes `output/trajectory.csv`.
- `scripts/plot_trajectory.py`: Plots the reference path, raw GPS points, motion-only path, and filtered path to `output/trajectory_plot.png`.

## Technical specifications

### Software and build

- **Language:** C++17 (no compiler extensions).
- **Build system:** CMake 3.16 or newer.
- **Math library:** Eigen 3.4.0, fetched automatically during configuration.
- **Plotting:** Python 3 with `pandas` and `matplotlib`.

### Filter model

- **Tracked state (5 values):** East position (m), North position (m), East velocity (m/s), North velocity (m/s), and heading angle (radians, wrapped to `[-pi, pi]`).
- **Initial uncertainty (`P_`):** `0.01` for East and North position; `0.0001` for velocities and heading.
- **Process noise (`Q`):** `0.002 * dt` for position and velocity terms; `0.0001 * dt` for heading.
- **GPS measurement noise (`R_`):** `2.25 m^2` on both East and North axes (matching a `1.5 m` standard deviation).

### Dataset parsers

- **KITTI OXTS (`loadKittiOxts`):** Projects WGS-84 latitude and longitude onto a local flat tangent plane (East, North, Up) centered on the first frame. Uses every 10th frame as a GPS update (`gps_stride = 10`) and adds simulated Gaussian noise with a 1.5 m standard deviation (`noise_seed = 1`).
- **Phyphox phone GPS (`loadPhyphoxGps`):** Reads tab-separated `Raw Data.csv` exports. Drops any fix with missing values, horizontal accuracy worse than 15.0 m, or speed at or below 0.4 m/s. Uses a flat-earth projection centered on the first kept fix. Because this export has no accelerometer or gyroscope data, acceleration and turn rate are set to zero, so the filter coasts at constant velocity between GPS fixes.

## Results

Each plot below uses the same four markers:

- **Ground truth (solid black line):** The reference path from the dataset (recorded positions in KITTI, or raw GPS fixes in the phone recording).
- **Noisy GPS (gray dots):** The individual GPS position updates fed into the filter.
- **IMU-only (dashed red line):** The path estimated from motion sensors alone, with no GPS corrections.
- **EKF fused (solid blue line):** The final position estimate produced by the filter.

### Dataset 1: KITTI OXTS sample (`data/sample_oxts`)

This dataset contains 20 frames spanning 9.50 seconds over a 43.91 m path (East: 0.00 to 31.88 m, North: 0.00 to 29.62 m). GPS updates arrive twice (frames 0 and 10) with simulated 1.5 m noise.

| Path | RMSE (m) | Mean error (m) | Max error (m) | Final error (m) |
| --- | --- | --- | --- | --- |
| Noisy GPS (2 updates) | 2.569 | 2.539 | 2.845 | 2.233 |
| EKF fused | 0.182 | 0.129 | 0.361 | 0.361 |
| IMU-only | 0.000 | 0.000 | 0.000 | 0.000 |

The filter rejects most of the 2.57 m GPS noise and stays within 0.36 m of the reference path across the full run. On this short, clean sample, the IMU-only path has zero drift against the reference.

![EKF trajectory plot for the KITTI OXTS sample](output/kitti_trajectory_plot.png)

### Dataset 2: Custom phone GPS recording (Phyphox)

The recording is a phyphox 1.3.0 "Location (GPS)" export from a Nothing phone (model A015), saved in this repo as `data/phone_gps_2026-12-09/`. The file the loader reads is `data/phone_gps_2026-12-09/Raw Data.csv`. It is a tab-separated table of time, latitude, longitude, speed, direction, and horizontal accuracy. Fixes worse than 15 m of horizontal accuracy, or moving at 0.4 m/s or slower, are dropped before the filter runs.

After those cuts, 309 GPS fixes remain, covering 309.29 seconds (about 5 minutes) and a 481.48 m route (East: -3.98 to 109.02 m, North: -19.30 to 164.20 m). Every kept fix triggers a GPS update. The export has no accelerometer or gyroscope samples, so the filter coasts at constant velocity between fixes.

| Path | RMSE vs. raw GPS (m) | Mean difference (m) | Max difference (m) | Final difference (m) |
| --- | --- | --- | --- | --- |
| EKF fused | 2.470 | 2.081 | 8.862 | 1.098 |
| IMU-only (no IMU data) | 116.759 | 109.420 | 176.033 | 20.690 |

Because the phone recording has no separate external ground truth, the raw GPS fixes serve as the reference column in `output/trajectory.csv`. The EKF smooths out jitter in the raw fixes while following the route, with its largest lag (8.86 m) occurring during initial velocity ramp-up and sharp turns. Because no IMU measurements are present, the IMU-only line remains fixed at the origin `(0, 0)`.

![EKF trajectory plot for the phone GPS dataset](output/trajectory_plot.png)
