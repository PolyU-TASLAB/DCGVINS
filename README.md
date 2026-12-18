# DC-GVINS: Tightly-Coupled Double-Difference GNSS for Collaborative Visual-Inertial Positioning

<p align="center">
  <a href="https://youtu.be/2zWdf0J1EU0"><img src="https://img.shields.io/badge/Video-YouTube-red?logo=youtube" alt="Video"></a>
  <a href="#citation"><img src="https://img.shields.io/badge/Paper-Under%20Review-blue" alt="Paper"></a>
  <a href="#license"><img src="https://img.shields.io/badge/License-GPL--3.0-green" alt="License"></a>
</p>

<p align="center">
  <img src="https://github.com/user-attachments/assets/6f7ff0ce-68c4-4690-9eaa-aef1d19712bd" width="90%" alt="DC-GVINS System Overview">
</p>

**DC-GVINS** integrates infrastructure-free double-difference (DD) GNSS pseudorange constraints into GNSS–visual–inertial state estimation. By using common-satellite observations between moving agents, the framework mitigates common-mode GNSS errors without requiring a fixed base station or pre-surveyed anchor during online estimation.

The public implementation uses a two-agent configuration: Agent M runs DC-GVINS, while Agent N independently runs GVINS and supplies its estimated position and GNSS observations. Reference trajectories are used only for offline evaluation.

## Key features

- **Infrastructure-free cooperation:** moving peers provide common-satellite observations for DD processing.
- **Tightly coupled optimization:** visual, inertial, GNSS pseudorange/Doppler and cooperative DD factors are integrated into the local sliding-window graph.
- **Distributed estimation:** the two agents maintain separate estimators; the released configuration uses unidirectional position information flow from N to M.
- **Quality-aware DD:** elevation, C/N0, communication-dependent weighting, shared-reference covariance, peer-position uncertainty and MAD-based outlier rejection.
- **Graceful degradation:** invalid or stale peer constraints are excluded, allowing independent GVINS estimation when cooperative information is unavailable.


### Adaptive DD weighting

The released implementation combines satellite elevation,
C/N0 and communication-dependent weights. A bounded rational
mapping is applied to the combined elevation and C/N0 weight,
with a fixed gain of 4 in the current engineering configuration.

The resulting weights are incorporated into the full DD
measurement covariance, accounting for shared-reference
correlations and peer-position uncertainty. MAD-based screening
is used to reject inconsistent DD observations.

The implementation details are available in
[`dd_adaptive_weighting.h`](estimator/src/factor/dd_adaptive_weighting.h)
and
[`gnss_dd_vector_factor_realtime.hpp`](estimator/src/factor/gnss_dd_vector_factor_realtime.hpp).

## 1. Requirements

The release was exercised on Ubuntu 20.04 with ROS Noetic. The older Ubuntu 16.04/ROS Kinetic instructions do not describe this release.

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

## 2. Build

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

## 3. Datasets

Two synchronized sensor-only runtime datasets are available for the two-agent demonstration. Large ROS bags are hosted externally; calibration, playback topic lists, checksums and the public reference CSV are included in `dataset/`.

| Sequence | Platform | Public playback | Agent M bag | Agent N bag | Reference |
|---|---|---:|---|---|---|
| Experiment 2 | UAV | ~159 s | [Download M][uav-m] | [Download N][uav-n] | [M RTK](dataset/experiment2/ground_truth/Agent_M_RTK_GT.csv) |
| Experiment 3 | Handheld | ~1600 s | [Download M][hand-m] | [Download N][hand-n] | [M RTK](dataset/experiment3/ground_truth/Agent_M_RTK_GT.csv) |

[uav-m]: https://www.dropbox.com/scl/fi/8zuv04oqbdtq47ez92q96/Agent_M_UAV.bag?rlkey=d2n4zjcpfo38kh33an0ao80qk&st=kyz8f5lf&dl=0
[uav-n]: https://www.dropbox.com/scl/fi/sfwym9a4x3h066vzjcbv7/Agent_N_UAV.bag?rlkey=mxt3wrnatrjiy65wayq2p1wgi&st=gcehrrck&dl=0
[hand-m]: https://www.dropbox.com/scl/fi/giwg1b4pmscphu2x770z5/Agent_M.bag?rlkey=z43e722t6rmhy8xju40bteqep&st=5ztt2on2&dl=0
[hand-n]: https://www.dropbox.com/scl/fi/aeqc0o9gx79057qie7z7n/Agent_N.bag?rlkey=9yu7dygivxy4wm1n8ozi39mdp&st=614txplf&dl=0

### Download and verify

From the repository root:

```bash
bash scripts/download_dataset.sh experiment2 "$HOME/dcgvins_datasets"
bash scripts/download_dataset.sh experiment3 "$HOME/dcgvins_datasets"
```

The download script uses SHA-256 checksums and stores bags with the exact filenames required by the launch scripts. Alternatively, download the bags manually using the links above and arrange them as follows, copying the accompanying support files from `dataset/`:

```text
dcgvins_datasets/
├── experiment2/
│   ├── runtime/
│   │   ├── Algorithm_Input/
│   │   │   ├── Agent_M_runtime.bag
│   │   │   ├── Agent_N_runtime.bag
│   │   │   └── playback_topics.txt
│   │   ├── Calibration/
│   │   └── SHA256SUMS
│   └── ground_truth/
│       ├── Agent_M_RTK_GT.csv
│       └── SHA256SUMS
└── experiment3/
    ├── runtime/
    │   ├── Algorithm_Input/
    │   │   ├── Agent_M_runtime_1600s.bag
    │   │   ├── Agent_N_runtime_1600s.bag
    │   │   └── playback_topics.txt
    │   ├── Calibration/
    │   └── SHA256SUMS
    └── ground_truth/
        ├── Agent_M_RTK_GT.csv
        └── SHA256SUMS
```

The runtime bags contain camera images, IMU measurements, raw GNSS observations, broadcast ephemerides and supporting GNSS information. Agent N's receiver accuracy fields are supplied separately for uncertainty weighting; reference positions and RTCM correction streams are not used as online positioning inputs. Agent N's online position comes from its standalone GVINS estimator.

The public release includes only the Agent M RTK reference trajectory. It supports independent evaluation of M's absolute positioning accuracy; validation of both agents' relative positioning accuracy requires both reference trajectories and is outside the scope of this public reference subset.

## 4. Run DC-GVINS

Run one experiment at a time. The launchers start a dedicated ROS master (port 11335), both estimators, the peer bridge and synchronized playback; RViz is started when a desktop display is available. The output directory must not already exist.

```bash
# From repository root
DATA="$HOME/dcgvins_datasets"
WS_M="$HOME/dcgvins_ws"
WS_N="$HOME/gvins_peer_ws"
mkdir -p "$HOME/dcgvins_results"

# Experiment 2: UAV
RUN_UAV="$HOME/dcgvins_results/uav_$(date +%Y%m%d_%H%M%S)"
bash scripts/run_exp2.sh "$DATA/experiment2/runtime" \
  "$WS_M" "$WS_N" "$RUN_UAV" 159

# Experiment 3: handheld
RUN_HAND="$HOME/dcgvins_results/handheld_$(date +%Y%m%d_%H%M%S)"
bash scripts/run_exp3.sh "$DATA/experiment3/runtime" \
  "$WS_M" "$WS_N" "$RUN_HAND" 1600
```

The launcher checks the active executables, cooperative subscriptions and actual DD factor insertion. A successful run produces `RUN_COMPLETE` and the following outputs:

```text
<output directory>/
├── agent_m/gnss_result.csv
├── agent_n/gnss_result.csv
├── agent_m/dd_weight_log_full.csv
├── agent_m/gnss_dd_result.csv
├── logs/
└── RUN_COMPLETE
```

To monitor the run from another terminal, set `RUN` to its output directory and execute:

```bash
python3 scripts/dd_runtime_monitor_v2.py "$RUN"
```

## 5. Evaluate absolute positioning accuracy

```bash
python3 scripts/evaluate_agent_m.py "$RUN_UAV" \
  "$DATA/experiment2/ground_truth/Agent_M_RTK_GT.csv" --tolerance 0.1

python3 scripts/evaluate_agent_m.py "$RUN_HAND" \
  "$DATA/experiment3/ground_truth/Agent_M_RTK_GT.csv" --tolerance 0.1
```

The evaluation uses valid RTK-fixed epochs (`valid_fix=1`, `fix_type=3`, `carr_soln=2`), monotonic one-to-one nearest timestamp matching within 100 ms by default, and ECEF-to-ENU conversion at each reference position. It reports horizontal, vertical and 3D RMSE, signed vertical bias, matching coverage and error percentiles. No reference-based alignment or fitted height offset is applied. Results are saved to `evaluation_agent_m.json` in the run directory.

### Release validation and scope

The following are direct evaluations of the original verified release configurations and public playback windows, using the original RTK reference data (metres):

| Sequence | Matched M epochs | Horizontal RMSE | Vertical RMSE | 3D RMSE |
|---|---:|---:|---:|---:|
| UAV | 708 | 1.662 | 2.057 | 2.645 |
| Handheld | 3544 | 3.965 | 4.490 | 5.990 |

These are release-run results, not a claim of exact reproduction of every manuscript table. The public playback intervals, engineering configuration (including the compiled DD weighting gain of 4), and evaluation coverage differ from some historical experiments; vertical accuracy discrepancies remain unresolved. Full baseline, communication-ablation and relative-accuracy reproduction is not included in this release subset.

## 6. Code organization

| Path | Purpose |
|---|---|
| `estimator/src/estimator.cpp` | Sliding-window optimization and DD factor integration |
| `estimator/src/real_time_dd_processor.cpp` | Online DD observation construction |
| `estimator/src/factor/gnss_dd_vector_factor_realtime.hpp` | Vector DD residual, covariance augmentation and whitening |
| `estimator/src/factor/dd_adaptive_weighting.h` | Adaptive DD weighting |
| `estimator/scripts/gvins_peer_bridge.py` | Peer state bridge |
| `config/experiment2/`, `config/experiment3/` | UAV and handheld configurations |
| `scripts/` | Build, playback, monitoring and evaluation |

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

DC-GVINS builds upon the following open-source projects:

- [GVINS](https://github.com/HKUST-Aerial-Robotics/GVINS)
- [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono)
- [gnss_comm](https://github.com/HKUST-Aerial-Robotics/gnss_comm)
- [camodocal](https://github.com/hengli/camodocal)
- [Ceres Solver](https://github.com/ceres-solver/ceres-solver)

We gratefully acknowledge their contributions.
Applicable third-party copyright and license notices are retained.
The historical repository license is preserved in
[LICENSE-APACHE-2.0](LICENSE-APACHE-2.0).
