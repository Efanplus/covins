# COVINS / COVINS-G — Project Guide for Claude

## Project Overview

COVINS (Collaborative Visual-Inertial SLAM) is a centralized collaborative SLAM system
where multiple agents (robots/cameras) simultaneously localize and jointly map an
environment. A central server back-end fuses maps contributed by all agents, detects
inter-agent loops, and produces a globally consistent collaborative map.

**COVINS-G** extends the original COVINS with a generic back-end that accepts ANY
Visual-Inertial Odometry (VIO) front-end, not just ORB-SLAM3.

## Repository Layout

```
covins/
├── covins_backend/       # Server-side backend (ROS package) — map fusion, loop closure, PGO
├── covins_comm/          # Shared communication library — protocol, message types, serialization
├── covins_frontend/      # COVINS-G generic VIO-to-backend ROS wrapper
├── orb_slam3/            # Modified ORB-SLAM3 frontend with COVINS integration
├── docs/                 # Documentation
├── docker/               # Docker deployment files
└── readme.md             # Main project readme (COVINS-G v2.0)
```

## Build System

- **Build tool**: catkin (ROS workspace)
- **ROS versions**: Melodic (Ubuntu 18.04), Noetic (Ubuntu 20.04)
- **Build command**: `catkin build covins_backend` or `./install_file.sh 8`
- **COVINS compile flag**: `COVINS_MOD` (defined in covins_comm typedefs_base.hpp)

## Submodule Responsibilities

### `covins_comm` — Shared Communication Foundation
- `CommunicatorBase`: abstract TCP socket communicator
- `MsgKeyframe` / `MsgLandmark`: serialized message types
- `config_comm.yaml`: server IP, port, agent count

### `covins_backend` — Server Backend
- `CovinsBackend`: TCP listener, spawns per-agent handlers, ROS services
- `MapManager`: readers-writer locked map registry, executes map merges
- `PlaceRecognition`: BoW detection → SE3 verification → loop correction / merge
- `Optimization`: Ceres-based GBA and PGO

### `covins_frontend` — Generic VIO Wrapper (COVINS-G)
- Wraps external VIO (VINS-Fusion, SVO-Pro, OpenVINS, RealSense T265/D455)
- Extracts ORB/SIFT features from images using external pose estimates

### `orb_slam3` — Full VIO Frontend
- Modified ORB-SLAM3; all changes guarded by `#ifdef COVINS_MOD`
- Loop closing disabled locally (`NO_LOOP_FINDER`) — deferred to backend

## Key Patterns

- **Map checkout**: always use `MapManager::CheckoutMapOrWait()` / `ReturnMap()`
- **Keyframe culling disabled** in ORB-SLAM3 to ensure complete KF sequence to backend
- **Agent IDs**: assigned by server on connect; used in all (id, client_id) pairs

## Architecture Documentation

A comprehensive architecture document covering all submodules, algorithms, data flows,
and design decisions is available at:

**[docs/architecture.md](docs/architecture.md)**

Key sections:
- Section 2: Module descriptions (covins_comm, orb_slam3, covins_frontend, covins_backend)
- Section 3: End-to-end data flow (ORB-SLAM3 path vs. COVINS-G generic path)
- Section 4: Algorithm reference table
- Section 5: Configuration file guide
- Section 6: COVINS vs COVINS-G comparison
- Section 7: Notable design decisions
