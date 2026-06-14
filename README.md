Depth calculation using stereo cameras 
# Stereo Camera Depth Perception Pipeline

> ROS2-based stereo vision pipeline for real-time metric depth estimation, obstacle detection, and navigation state publishing.

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue?style=flat-square)
![Python](https://img.shields.io/badge/Python-3.10%2B-blue?style=flat-square)
![OpenCV](https://img.shields.io/badge/OpenCV-contrib%204.x-green?style=flat-square)
![Platform](https://img.shields.io/badge/Platform-ARM%20%7C%20x86__64-lightgrey?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-lightgrey?style=flat-square)

---

## Overview

This pipeline takes rectified grayscale image pairs from a calibrated stereo camera, computes sub-pixel disparity using **StereoSGBM** with a **Weighted Least Squares (WLS) filter**, and converts disparity to metric depth in metres. The scene is segmented into three navigational zones — **STOP**, **CAUTION**, and **CLEAR** — with a hysteresis-stabilised state machine to suppress transient false detections.

Two ROS2 nodes cover complementary detection tasks:

| Node | Purpose |
|---|---|
| `obj7` | General obstacle detection, temporal smoothing, navigation state publisher |
| `table5` | High-precision thin-object and table-leg detection using depth-gated Canny edges |

---

## Architecture

```
┌──────────────────────────────────────────────────────────────┐
│                        STEREO CAMERA                         │
│          Left image (mono8)      Right image (mono8)         │
└────────────────┬────────────────────────┬────────────────────┘
                 │                        │
         ┌───────▼────────┐      ┌────────▼───────┐
         │  Gaussian blur │      │  Gaussian blur  │
         │   3×3 kernel   │      │   3×3 kernel    │
         └───────┬────────┘      └────────┬────────┘
                 │                        │
                 └───────────┬────────────┘
                             │
                  ┌──────────▼──────────┐
                  │    StereoSGBM       │
                  │  mode = SGBM_3WAY   │
                  │  numDisparities: 128–240  │
                  │  blockSize: 5       │
                  │  P1 / P2 smoothness │
                  └──────────┬──────────┘
                             │
                  ┌──────────▼──────────┐
                  │  Weighted Least     │
                  │  Squares (WLS)      │
                  │  Filter             │
                  │  λ = 8000           │
                  │  σColor = 1.2       │
                  │  Left + Right pass  │
                  └──────────┬──────────┘
                             │
                  ┌──────────▼──────────┐
                  │  Metric depth       │
                  │  Z = (fx × b) / d   │
                  │  Clip: 0.1m–max     │
                  └──────────┬──────────┘
                             │
              ┌──────────────▼──────────────┐
              │      Depth post-processing   │
              │  3σ outlier rejection        │
              │  Temporal EMA  (α = 0.3)     │
              │  Bilateral filter            │
              │  Median blur (5×5)           │
              └──────────────┬──────────────┘
                             │
                  ┌──────────▼──────────┐
                  │  Floor plane        │
                  │  rejection          │
                  │  Camera-frame Y     │
                  │  projection ≈ −0.9m │
                  └──────────┬──────────┘
                             │
              ┌──────────────▼──────────────┐
              │   Depth-zone object detect   │
              │  Morphological open + close  │
              │  Contour extraction          │
              │  Aspect ratio + height filter│
              │  STOP / CAUTION / CLEAR      │
              └──────┬──────────────┬────────┘
                     │              │
        ┌────────────▼──┐    ┌──────▼──────────────┐
        │ /stereo/       │    │  /state       │
        │  depth_image   │    │  STOP/CAUTION/CLEAR  │
        │  (32FC1)       │    │  @ 10 Hz             │
        └───────────────┘    └─────────────────────┘
```

---

## Pipeline stages

### 1. Gaussian blur
Both rectified left and right grayscale frames are smoothed with a 3×3 Gaussian kernel before matching to suppress sensor noise and reduce false edge responses in the disparity computation.

### 2. StereoSGBM — Semi-Global Block Matching
Disparity maps are computed in both directions (left→right and right→left) using OpenCV's `StereoSGBM` in `SGBM_3WAY` mode. Smoothness penalties P1 and P2 are derived from block size to penalise fronto-parallel and slanted surface discontinuities respectively.

| Parameter | Value |
|---|---|
| numDisparities | 128 (obj7) / 240 (table5) |
| blockSize | 5 |
| disp12MaxDiff | 2–3 |
| uniquenessRatio | 10–12 |
| speckleWindowSize | 20–100 |
| speckleRange | 2–16 |
| preFilterCap | 31–63 |
| mode | STEREO_SGBM_MODE_SGBM_3WAY |

### 3. Weighted Least Squares (WLS) filter
The WLS filter (`cv2.ximgproc`) combines the left and right disparity maps to enforce left-right consistency, refine depth edges, and reduce streaking artefacts near occlusion boundaries.

| Parameter | Value | Effect |
|---|---|---|
| Lambda (λ) | 8000 | Controls spatial smoothness — higher = smoother |
| SigmaColor (σ) | 1.2 | Controls edge sensitivity — lower = sharper depth edges |

### 4. Metric depth estimation
Disparity values are converted to metric depth in metres using the stereo triangulation formula:

```
Z = (f_x × baseline) / disparity
```

Invalid pixels (disparity ≤ 0) and out-of-range depths are zeroed.

### 5. Depth post-processing
A multi-stage filtering chain is applied to the raw depth map:

- **3σ outlier rejection** — pixels deviating more than 3 standard deviations from the frame mean are discarded
- **Temporal EMA** — exponential moving average across frames with α = 0.3 blends the current frame with history, suppressing flicker
- **Bilateral filter** — edge-preserving spatial smoothing (d=9, σColor=0.3, σSpace=20)
- **Median blur** — 5×5 median filter removes remaining speckle artefacts

### 6. Floor plane rejection
Depth pixels are back-projected into 3D camera coordinates. Pixels whose Y-axis value in camera space falls within the floor band (≈ −0.9 m) are masked out, preventing floor patches from triggering false obstacle detections.

### 7. Object detection and zone classification
Cleaned depth masks are processed per navigational zone:

- Morphological open and close (5×5 and 7×7 kernels) remove noise and fill gaps
- Contours extracted with `RETR_EXTERNAL` and `CHAIN_APPROX_SIMPLE`
- Each contour is filtered by: minimum area, aspect ratio (rejects wide flat floor patches), minimum height, and a minimum-depth threshold
- Objects must touch the bottom detection boundary and have ≥ 30% overlap with the detection zone to qualify

### 8. Navigation state — hysteresis stabilisation
Raw per-frame states are fed into a 5-frame rolling window. A state transition is committed only when at least 3 of the last 5 frames agree on the new state, preventing rapid flickering between zones at range boundaries.

---

## Navigation zones

| State | Depth range | Meaning |
|---|---|---|
| **STOP** | 0.5 m – 1.5 m | Obstacle at immediate stopping distance |
| **CAUTION** | 1.5 m – 3.5 m | Obstacle within approach zone, reduce speed |
| **CLEAR** | > 3.5 m | Path clear, normal operation |

State is published at **10 Hz** on `/state` as a `std_msgs/String`.

---

## Camera intrinsics

Update these values to match your stereo camera calibration output (`camera_info` or manual calibration):

| Parameter | Value | Description |
|---|---|---|
| f_x | 262.29 px | Focal length, horizontal axis |
| f_y | 262.29 px | Focal length, vertical axis |
| c_x | 335.29 px | Principal point, horizontal |
| c_y | 186.11 px | Principal point, vertical |
| baseline | 0.12 m | Left–right camera separation |

---

## ROS2 topics

| Topic | Message type | Direction | Description |
|---|---|---|---|
| `/left_grey` | `sensor_msgs/Image` | Subscriber | Rectified left grayscale image (mono8) |
| `/right_grey` | `sensor_msgs/Image` | Subscriber | Rectified right grayscale image (mono8) |
| `/stereo/depth_image` | `sensor_msgs/Image` | Publisher | Metric depth map (32FC1, metres) |
| `/state` | `std_msgs/String` | Publisher | Navigation state at 10 Hz |

---

## Dependencies

### ROS2 Humble (Ubuntu 22.04)

```bash
# Set locale
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Add ROS2 apt repository
sudo apt install -y software-properties-common curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) \
  signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu \
  $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS2 desktop and build tools
sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions

# Source ROS2 (add to ~/.bashrc for persistence)
source /opt/ros/humble/setup.bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```

### ROS2 Python packages

```bash
sudo apt install -y \
  ros-humble-cv-bridge \
  ros-humble-sensor-msgs \
  python3-rclpy
```

### Python dependencies

```bash
# OpenCV with contrib modules (required for cv2.ximgproc WLS filter)
pip install opencv-contrib-python numpy

# Verify ximgproc is available
python3 -c "import cv2; print(cv2.ximgproc)"
```

> **Note:** `opencv-python` (without contrib) does **not** include `cv2.ximgproc`. You must install `opencv-contrib-python` for the WLS filter to work.

---

## Installation

```bash
# 1. Create and build your ROS2 workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# 2. Clone this repository
git clone https://github.com/<your-username>/<your-repo>.git

# 3. Build the workspace
cd ~/ros2_ws
colcon build --symlink-install

# 4. Source the workspace
source install/setup.bash
```

---

## Quick start

### Obstacle detection node (`obj7`)

```bash
ros2 run <your_package> obj7 \
  --baseline 0.12 \
  --num_disparities 128 \
  --block_size 5 \
  --max_depth 10.0 \
  --bottom_crop_ratio 0.0
```

### Thin-object / table-leg detection node (`table5`)

```bash
ros2 run <your_package> table5 \
  --baseline 0.12 \
  --num_disparities 240 \
  --block_size 5 \
  --min_dist 0.3 \
  --max_dist 1.0
```

### CLI arguments

| Argument | Default | Description |
|---|---|---|
| `--baseline` | `0.12` | Camera baseline in metres |
| `--num_disparities` | `128` / `240` | Number of disparity levels (must be multiple of 16) |
| `--block_size` | `5` | SAD window size for block matching |
| `--max_depth` | `10.0` | Maximum valid depth in metres |
| `--min_dist` | `0.3` | Minimum depth gate for edge detection (table5 only) |
| `--max_dist` | `1.0` | Maximum depth gate for edge detection (table5 only) |
| `--bottom_crop_ratio` | `0.0` | Fraction of bottom rows to crop from depth map |

---

## Visualisation windows

| Window | Content |
|---|---|
| `state` | Live camera feed with bounding boxes, depth labels, and colour-coded navigation state strip |
| `1. Raw Canny Edges` | Pixel-level edge map from Gaussian-blurred left frame (table5) |
| `2. Final Contours (Left Aligned)` | Depth-gated contours overlaid on rectified left image (table5) |
| `3. Depth Heatmap` | JET colormap disparity visualisation (table5) |

---

## Tuning guide

### Disparity quality
- Increase `--num_disparities` for longer range but higher compute cost
- Decrease `--block_size` (minimum 3) for finer detail; increase for noisier environments

### Detection sensitivity
- Raise `min_area` thresholds inside the node to reduce floor false positives
- Tighten `floor_height` (default −0.9 m) to match your camera mounting height

### Depth stability
- Increase temporal EMA alpha (α) closer to 1.0 for faster response; closer to 0.0 for smoother output
- Adjust hysteresis window size and threshold for faster or slower state transitions

---

## Project structure

```
stereo-depth-pipeline/
├── README.md
├── docs/
│   ├── architecture.png        # Pipeline architecture diagram
│   ├── depth_heatmap.gif       # Depth colormap demo
│   └── state_demo.gif       # STOP/CAUTION/CLEAR state demo
├── <your_package>/
│   ├── obj7.py                 # Obstacle detection + nav state node
│   └── table5.py               # Thin-object edge detection node
├── package.xml
├── setup.py
└── LICENSE
```

---

## License

MIT License. See [LICENSE](./LICENSE) for details.

---

## Acknowledgements

- [OpenCV](https://opencv.org/) — StereoSGBM and ximgproc WLS filter
- [ROS2](https://docs.ros.org/en/humble/) — Humble Hawksbill middleware
