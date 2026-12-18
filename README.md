<h1 align="center">DC-GVINS</h1>
<p align="center"><strong>Tightly-Coupled Double-Difference GNSS for Cooperative Visual-Inertial Positioning</strong></p>
<p align="center">Trustworthy AI and Autonomous Systems Laboratory · The Hong Kong Polytechnic University</p>

<p align="center">
  <a href="https://youtu.be/2zWdf0J1EU0"><img src="https://img.shields.io/badge/Video-YouTube-red?logo=youtube" alt="Video"></a>
  <a href="#datasets"><img src="https://img.shields.io/badge/Datasets-UAV%20%7C%20Handheld-blue" alt="Datasets"></a>
  <img src="https://img.shields.io/badge/Ubuntu-20.04-orange?logo=ubuntu" alt="Ubuntu 20.04">
  <img src="https://img.shields.io/badge/ROS-Noetic-22314e?logo=ros" alt="ROS Noetic">
  <a href="#license"><img src="https://img.shields.io/badge/License-GPL--3.0-green" alt="GPL-3.0"></a>
</p>

<p align="center">
  <a href="#overview">Overview</a> · <a href="#installation">Installation</a> · <a href="#datasets">Datasets</a> · <a href="#run-the-system">Run</a> · <a href="#visualization-and-runtime-monitoring">Visualization</a> · <a href="#citation">Citation</a>
</p>

## Overview

**DC-GVINS** integrates double-difference (DD) GNSS pseudorange constraints into a GNSS–visual–inertial sliding-window estimator. Moving agents share common-satellite observations and estimated peer positions, without requiring a fixed base station or pre-surveyed anchor during online estimation.

<p align="center">
  <img src="https://github.com/user-attachments/assets/6f7ff0ce-68c4-4690-9eaa-aef1d19712bd" width="90%" alt="DC-GVINS system architecture">
</p>

Agent M runs DC-GVINS; Agent N independently runs GVINS and supplies its estimated position and GNSS observations. The released setup uses unidirectional peer-position information flow from N to M.

### Key features

- **Tightly coupled estimation:** visual, inertial, GNSS pseudorange/Doppler and cooperative DD constraints.
- **Quality-aware cooperation:** elevation, C/N0 and communication-dependent weighting, with MAD-based screening.
- **Uncertainty-aware DD factors:** full shared-reference covariance, peer-position uncertainty propagation and Cholesky whitening.
- **Graceful degradation:** invalid or stale cooperative constraints are excluded; the local estimator can operate without them.
- **Live diagnostics:** dual-agent RViz trajectories, terminal playback progress and real-time DD monitoring.

### Adaptive DD weighting

The released engineering configuration uses a bounded rational mapping of the combined elevation and C/N0 weight (fixed gain of 4), followed by communication-dependent scaling. The resulting weights scale the full DD measurement covariance; peer-position uncertainty is then added separately. See [`dd_adaptive_weighting.h`](estimator/src/factor/dd_adaptive_weighting.h) and [`gnss_dd_vector_factor_realtime.hpp`](estimator/src/factor/gnss_dd_vector_factor_realtime.hpp).

## Installation

### Requirements


The release was exercised on Ubuntu 20.04 with ROS Noetic. 

| Component | Tested environment |
|---|---|
| OS / ROS | Ubuntu 20.04 / ROS Noetic |
| Compiler | GCC 9.4, C++14 |
| Eigen | 3.3.7 |
| Ceres Solver | 1.14.0 |
| OpenCV | 4.2 |
| Python | 3.8, NumPy |

Install the ROS Noetic desktop environment and system dependencies (requires a configured ROS Noetic package repository):

```bash
sudo apt-get update
sudo apt-get install -y git curl cmake build-essential \
  libeigen3-dev libceres-dev libopencv-dev libboost-all-dev \
  libatlas-base-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev \
  python3-numpy python3-yaml python3-rospkg \
  ros-noetic-desktop-full ros-noetic-cv-bridge \
  ros-noetic-image-transport ros-noetic-message-filters ros-noetic-tf
```

For real-world deployment, a camera, IMU, raw-measurement GNSS receiver (e.g. u-blox F9P), camera–IMU calibration and a peer-to-peer communication link are required. The released sequences use a monocular visual–inertial configuration.

### Build


```bash
git clone https://github.com/PolyU-TASLAB/DCGVINS.git
cd DCGVINS
bash scripts/build.sh "$HOME/dcgvins_ws" "$HOME/gvins_peer_ws"
```

Use **new, non-existing workspace paths**. The build script maintains separate ROS workspaces to avoid conflicts between the two packages named `gvins`.

The pinned dependencies are:

- [gnss_comm](https://github.com/HKUST-Aerial-Robotics/gnss_comm), commit `a2035fec1cc427bba184d25ff1fde8dcf23c9ce1`.
- [GVINS](https://github.com/HKUST-Aerial-Robotics/GVINS), commit `d2cf40b49c6eb0e6ad3caa4f613713983be3fd74`, with the compatibility patch in `dependencies/agent_n_gvins.patch`.

See `dependencies/versions.txt` for the recorded build environment. The DC-GVINS build and DD vector-factor regression test were verified locally; the dual-agent playback was validated using the existing patched standalone GVINS workspace. A fresh end-to-end build of the public peer workspace should be checked before claiming clean-install reproduction.

## Datasets

Two synchronized, sensor-only playback datasets are provided for the public two-agent demonstration. ROS bags are hosted on Dropbox; calibration files, playback topic lists and SHA-256 manifests are included in the repository.

| Platform | Playback duration (approx.) | Agent M | Agent N |
|---|---:|---|---|
| **UAV** | 159 s | [Agent_M_UAV.bag][uav-m] | [Agent_N_UAV.bag][uav-n] |
| **Handheld** | 1600 s | [Agent_M.bag][hand-m] | [Agent_N.bag][hand-n] |

[uav-m]: https://www.dropbox.com/scl/fi/8zuv04oqbdtq47ez92q96/Agent_M_UAV.bag?rlkey=d2n4zjcpfo38kh33an0ao80qk&st=kyz8f5lf&dl=0
[uav-n]: https://www.dropbox.com/scl/fi/sfwym9a4x3h066vzjcbv7/Agent_N_UAV.bag?rlkey=mxt3wrnatrjiy65wayq2p1wgi&st=gcehrrck&dl=0
[hand-m]: https://www.dropbox.com/scl/fi/giwg1b4pmscphu2x770z5/Agent_M.bag?rlkey=z43e722t6rmhy8xju40bteqep&st=5ztt2on2&dl=0
[hand-n]: https://www.dropbox.com/scl/fi/aeqc0o9gx79057qie7z7n/Agent_N.bag?rlkey=9yu7dygivxy4wm1n8ozi39mdp&st=614txplf&dl=0

The public datasets contain camera images, IMU measurements, raw GNSS observations, broadcast ephemerides and supporting GNSS information. Agent N's receiver-reported accuracy fields support peer uncertainty weighting; its online position is estimated by standalone GVINS. Reference trajectories and RTCM correction streams are not required as online estimator inputs. Reference trajectories are not distributed in this release.

### Download and verify

Run from the repository root on Ubuntu:

```bash
bash scripts/download_dataset.sh uav "$HOME/dcgvins_datasets"
bash scripts/download_dataset.sh handheld "$HOME/dcgvins_datasets"
```

The script downloads the two bags, copies the associated support files and checks the SHA-256 hashes. The local filenames match the Dropbox filenames in the table. Alternatively, download manually and copy the corresponding runtime support files into the following layout:

```text
dcgvins_datasets/
├── uav/
│   └── runtime/
│       ├── Algorithm_Input/
│       │   ├── Agent_M_UAV.bag
│       │   ├── Agent_N_UAV.bag
│       │   └── playback_topics.txt
│       ├── Calibration/
│       └── SHA256SUMS
└── handheld/
    └── runtime/
        ├── Algorithm_Input/
        │   ├── Agent_M.bag
        │   ├── Agent_N.bag
        │   └── playback_topics.txt
        ├── Calibration/
        └── SHA256SUMS
```

The repository's existing internal configuration and launcher paths are retained for compatibility. The downloadable demonstration subset is named by platform, not by manuscript experiment number.

## Run the system

Use separate Ubuntu terminals from the repository root. Run only one demonstration at a time because the launchers share an isolated ROS master on port `11335`. Choose a new output directory for each run.

### Terminal 1 — Estimation and synchronized playback

```bash
DATA="$HOME/dcgvins_datasets"
WS_M="$HOME/dcgvins_ws"
WS_N="$HOME/gvins_peer_ws"
mkdir -p "$HOME/dcgvins_results"

# UAV demonstration
RUN="$HOME/dcgvins_results/uav_demo"
bash scripts/run_exp2.sh "$DATA/uav/runtime" \
  "$WS_M" "$WS_N" "$RUN" 159
```

<details>
<summary>Run the handheld demonstration instead</summary>

```bash
DATA="$HOME/dcgvins_datasets"
WS_M="$HOME/dcgvins_ws"
WS_N="$HOME/gvins_peer_ws"
mkdir -p "$HOME/dcgvins_results"
RUN="$HOME/dcgvins_results/handheld_demo"
bash scripts/run_exp3.sh "$DATA/handheld/runtime" \
  "$WS_M" "$WS_N" "$RUN" 1600
```

</details>

The launcher starts the ROS master, Agent M, Agent N, the peer bridge and synchronized playback. It checks active executables, cooperative subscriptions and actual DD fusion; progress is reported in this terminal. RViz starts automatically if a desktop display is available.

## Visualization and runtime monitoring

### RViz — Dual-agent trajectories

| Display | ROS topic |
|---|---|
| Agent M — DC-GVINS (green) | `/dual_visualization/agent_m` |
| Agent N — Standalone GVINS (blue) | `/dual_visualization/agent_n` |

If RViz does not open automatically, use another terminal while the launcher is active:

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/dcgvins_ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11335
export ROS_IP=127.0.0.1
RUN="$HOME/dcgvins_results/uav_demo"  # use the same directory as Terminal 1
rviz -d "$RUN/dual_gvins.rviz"
```

### Terminal 2 — Live DD monitor

After Terminal 1 has created the output directory, open a second terminal in the repository root:

```bash
RUN="$HOME/dcgvins_results/uav_demo"  # change to handheld_demo if applicable
python3 scripts/dd_runtime_monitor_v2.py "$RUN"
```

The monitor reports local estimation activity, DD observations, adaptive weights, communication delay, peer-position updates, MAD diagnostics, actual DD factor insertion, solver status and positioning warnings. DD observation log rows alone do not establish that the corresponding factors entered the graph.

### Terminal 3 — Estimator and peer status

```bash
RUN="$HOME/dcgvins_results/uav_demo"  # use the same run directory
tail -F "$RUN/logs/agent_m.log" "$RUN/logs/agent_n_gvins.log" "$RUN/logs/bridge.log" \
  | grep --line-buffered -E 'GNSS ready|PEER_SOURCE|DCGVINS_FUSION_STATUS|DD Summary|WARN|ERROR'
```

The fusion status distinguishes inserted DD factor blocks from the raw observation count. `solver_usable=1` indicates the solver reported a usable solution, not a guarantee of positioning accuracy. Stop the monitoring terminals with Ctrl+C independently of the launcher.

### Runtime outputs

```text
<run directory>/
├── agent_m/
│   ├── gnss_result.csv
│   ├── gnss_dd_result.csv
│   ├── dd_weight_log_full.csv
│   └── dd_mad_shadow.csv
├── agent_n/gnss_result.csv
├── dual_gvins.rviz
├── logs/
└── RUN_COMPLETE
```

`RUN_COMPLETE` indicates successful completion of the launcher's runtime checks. The released code and playback datasets support system demonstration; this subset does not provide a complete reproduction of all manuscript experiments or accuracy tables.

## Code organization

| Path | Description |
|---|---|
| [`estimator/`](estimator/) | DC-GVINS estimation and DD processing |
| [`estimator/src/factor/gnss_dd_vector_factor_realtime.hpp`](estimator/src/factor/gnss_dd_vector_factor_realtime.hpp) | DD vector residual, covariance and whitening |
| [`estimator/src/factor/dd_adaptive_weighting.h`](estimator/src/factor/dd_adaptive_weighting.h) | Adaptive weighting |
| [`camera_model/`](camera_model/) · [`feature_tracker/`](feature_tracker/) | Visual front end |
| [`config/`](config/) | Agent configurations and RViz settings |
| [`dataset/`](dataset/) | Runtime dataset support files |
| [`dependencies/`](dependencies/) | Pinned dependency versions and peer patch |
| [`scripts/`](scripts/) | Build, download, playback and monitoring tools |

## Citation


If you find this work useful, please cite:

```bibtex
@article{qiu2026dcgvins,
  title  = {Tightly-Coupled Double-Difference GNSS for Cooperative Visual-Inertial Positioning of Connected Transportation Agents in Urban Environments},
  author = {Qiu, Shaoting and Wen, Weisong and Hu, Jiahao and Zhao, Jiaqi and Wang, Yingying},
  year   = {2026},
  note   = {Manuscript under review}
}
```

The citation information will be updated after publication.

## License

This project is released under the **GNU General Public License v3.0 (GPL-3.0)**. You may use, modify and redistribute this software subject to the GPL-3.0 terms. Preserve applicable copyright and license notices. Commercial use is not prohibited; distribution of covered modified or derivative software must comply with the license. See [LICENSE](LICENSE). For academic use, please cite the corresponding paper. Dataset access does not imply that software licensing terms automatically apply to the data.

### License notice

```text
DC-GVINS: Tightly-Coupled Double-Difference GNSS for Collaborative Visual-Inertial Positioning
Copyright (C) 2025-2026 PolyU TASLAB

This program is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, version 3.

This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY. See the GNU General Public License for more details.
```

## Disclaimer

This repository is provided for research and educational purposes. The software is not certified for safety-critical navigation, autonomous driving, aviation or other mission-critical applications. Users are responsible for validating the system before deployment.

## Acknowledgements

This work was supported by the Smart Traffic Fund under the project "Development of an Assisted Navigation and Collision Avoidance System using AI and Location-based Service" (project no. PSRI/73/2309/PR).

### Open-source acknowledgements

DC-GVINS builds upon [GVINS](https://github.com/HKUST-Aerial-Robotics/GVINS), [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono), [gnss_comm](https://github.com/HKUST-Aerial-Robotics/gnss_comm), [camodocal](https://github.com/hengli/camodocal) and [Ceres Solver](https://github.com/ceres-solver/ceres-solver). We gratefully acknowledge their contributions. Preserve applicable third-party copyright and license notices. The historical repository license is preserved in [LICENSE-APACHE-2.0](LICENSE-APACHE-2.0).
