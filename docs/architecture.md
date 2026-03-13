# COVINS / COVINS-G — System Architecture

## 1. System Overview

COVINS (Collaborative Visual-Inertial SLAM) is a **centralized collaborative SLAM framework** that enables multiple robots/agents to simultaneously localize and jointly map a shared environment. A central **server back-end** runs on a local machine or cloud instance; each robot runs a **front-end** that performs its own Visual-Inertial Odometry (VIO) and streams keyframes to the server over TCP.

**COVINS-G** (v2.0) extends the system with a generic server back-end that can accept any VIO front-end — not only ORB-SLAM3.

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                             COVINS Server (covins_backend)                   │
│                                                                             │
│  ┌───────────────┐   ┌─────────────────────────────────────────────────┐   │
│  │ CovinsBackend │   │                  MapManager                     │   │
│  │ TCP Listener  │   │  ┌──────────┐  ┌──────────┐  ┌──────────────┐  │   │
│  └──────┬────────┘   │  │  Map A   │  │  Map B   │  │  Merged Map  │  │   │
│         │            │  └──────────┘  └──────────┘  └──────────────┘  │   │
│         │ per agent  │  Global KeyframeDatabase (DBoW2)                │   │
│         ▼            └─────────────────────────────────────────────────┘   │
│  ┌───────────────┐         ▲                                               │
│  │  AgentHandler │─────────┤                                               │
│  │  (per agent)  │         │                                               │
│  │  ┌──────────┐ │   ┌─────┴────────────┐   ┌──────────────────────────┐  │
│  │  │Communicator│ │   │ PlaceRecognition │   │      Optimization        │  │
│  │  │ (backend) │ │   │  BoW Detection   │   │  GlobalBA / PoseGraphOpt │  │
│  │  └──────────┘ │   │  SE3 Verification│   │  (Ceres Solver)          │  │
│  └───────────────┘   │  Loop Correction │   └──────────────────────────┘  │
│                      └──────────────────┘                                   │
└─────────────────────────────────────────────────────────────────────────────┘
         ▲                    ▲
         │ TCP (keyframes,    │ TCP (keyframes,
         │ landmarks)         │ landmarks)
         │                    │
┌────────┴──────┐   ┌─────────┴──────┐
│  Agent 1      │   │  Agent 2       │
│  (ORB-SLAM3   │   │  (COVINS-G     │
│   frontend)   │   │   frontend:    │
│               │   │  VINS-Fusion / │
│  Tracking     │   │  SVO / OpenVINS│
│  LocalMapping │   │  T265 / D455)  │
│  Communicator │   │  FrontendWrapper│
└───────────────┘   └────────────────┘
```

---

## 2. Module Descriptions

### 2.1 covins_comm — Shared Communication Library

**Role**: The foundational shared library used by all other modules. Defines communication protocol, serialized message types, and the base communicator class.

**Key components**:

| File | Purpose |
|------|---------|
| `typedefs_base.hpp` | System-wide type aliases; defines `COVINS_MOD` compile flag |
| `communicator_base.hpp/.cpp` | Abstract TCP communicator; send/receive buffer loops |
| `msgs/msg_keyframe.hpp/.cpp` | `MsgKeyframe` struct — serialized keyframe payload |
| `msgs/msg_landmark.hpp/.cpp` | `MsgLandmark` struct — serialized landmark payload |
| `config_comm.hpp/.cpp` | Loads `config_comm.yaml` (server IP, port, agent limits) |

**MsgKeyframe fields**:
- `id`: `(keyframe_index, client_id)` pair
- `timestamp`
- `calibration`: VICalibration (Tsc extrinsics, camera model, distortion, IMU noise params)
- `keypoints_distorted` / `keypoints_undistorted`: feature pixel positions
- `keypoints_aors`: angle, octave, response, size per feature
- `descriptors`: ORB or SIFT descriptor matrix (cv::Mat)
- `T_sref_s`: relative pose from previous (reference) keyframe to this keyframe (in IMU/body frame)
- `predecessor_id` / `successor_id`: keyframe chain links
- `lin_acc` / `ang_vel` / `dt`: raw IMU measurements for preintegration (ORB-SLAM3 frontend only)
- `velocity` / `bias_accel` / `bias_gyro`: VIO state (ORB-SLAM3 frontend only)
- `landmarks`: map of `feature_index → (landmark_id, client_id)`

**MsgLandmark fields**:
- `id`: `(landmark_id, client_id)`
- `pos_ref`: 3D position in reference keyframe's body frame
- `observations`: map of `(kf_id, client_id) → feature_index`

**Network protocol**: raw binary serialization (Cereal library) over TCP sockets. Each message is prefixed with its byte size.

---

### 2.2 orb_slam3 — Full VIO Frontend (Original COVINS)

**Role**: Modified fork of [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) that runs a complete VI-SLAM pipeline on the agent and streams keyframes + map points to the COVINS server.

**COVINS modifications** are guarded by `#ifdef COVINS_MOD`. Two additional compile defines control behavior:
- `NO_LOOP_FINDER`: disables local loop closing (loop closure delegated to backend)
- `NO_RELOC`: disables local relocalization

#### VI-SLAM Pipeline

```
Camera frames + IMU measurements
        │
        ▼
  Tracking (main thread)
  ├─ Extract ORB features (ORBextractor)
  ├─ Preintegrate IMU (ImuTypes::Preintegrated)
  ├─ Estimate pose:
  │   ├─ TrackWithMotionModel()
  │   ├─ TrackReferenceKeyFrame()
  │   └─ TrackLocalMap() — refine against local map
  └─ NeedNewKeyFrame() → CreateNewKeyFrame()
        │
        ▼ [new KeyFrame inserted]
  LocalMapping (separate thread)
  ├─ ProcessNewKeyFrame()          — add to covisibility graph
  ├─ CreateNewMapPoints()          — triangulate 3D landmarks
  ├─ MapPointCulling()             — remove low-quality points
  ├─ SearchInNeighbors()           — fuse duplicate landmarks
  ├─ LocalInertialBA()             — optimize local window (Ceres/g2o)
  │   └─ outputs local_kfs list for backend update propagation
  ├─ [KeyFrameCulling DISABLED under COVINS_MOD]
  └─ Wait for IMU init + N keyframes, then drain kf_out_buffer_
        │
        ▼
  Communicator (separate thread)
  ├─ ProcessKfBuffer()
  │   ├─ kf->ConvertToMsg()          — serialize KF pose, features, IMU preintegration
  │   └─ mp->ConvertToMsg()          — serialize each observed landmark
  └─ PassDataBundle() → TCP send queue → Server
```

**Key data structures**:

| Class | Key COVINS additions |
|-------|---------------------|
| `KeyFrame` | `keys_eigen_`, `sent_once_`, `ConvertToMsg()`, `ConvertPreintegrationToMsg()` |
| `MapPoint` | `sent_once_`, `ConvertToMsg()` |
| `LocalMapping` | `kf_out_buffer_`, `comm_`, `SetComm()`, `IsCommInitialized()` |
| `System` | `comm_` shared_ptr, `thread_comm_` |
| `Communicator` | inherits `CommunicatorBase`; `ProcessKfBuffer()`, `PassKfToComm()` |

**IMU preintegration data** (`ConvertPreintegrationToMsg`): Raw per-measurement `(dt, lin_acc_x/y/z, ang_vel_x/y/z)` vectors. The backend can re-integrate these with updated biases.

---

### 2.3 covins_frontend — Generic VIO Wrapper (COVINS-G)

**Role**: Lightweight ROS node that bridges **any external VIO system** to the COVINS-G backend without running its own VIO. It subscribes to an image topic and an odometry topic from the external VIO, extracts features independently, and sends keyframes to the backend.

```
External VIO (VINS-Fusion / SVO-Pro / OpenVINS / RealSense T265)
         │                        │
  /camera/image_raw         /cam_odom (nav_msgs/Odometry)
         │                        │
         └──────────┬─────────────┘
                    │ ApproximateTime synchronizer
                    ▼
         FrontendWrapper::imageCallbackTF()
         ├─ Convert odometry to Eigen T_wc
         ├─ Check keyframe thresholds (t_min, r_min)
         ├─ [New keyframe]:
         │   ├─ Undistort image if fisheye (T265)
         │   ├─ Extract ORB features for place recognition (nFeaturesPR)
         │   ├─ Extract ORB or SIFT features for matching (nFeatures)
         │   ├─ Compute T_sref_s relative pose
         │   └─ convertToMsg() → MsgKeyframe
         └─ comm_->PassDataBundle()
                    │
                    ▼
         Communicator::Run() → TCP → Backend
```

**Supported front-ends and cameras**:

| Frontend | Config | Key differences vs. ORB-SLAM3 path |
|----------|--------|-------------------------------------|
| VINS-Fusion (EuRoC) | `EuRoC.yaml` | No IMU preintegration data; relative pose only |
| VINS-Fusion (D455) | `d455.yaml` | 848×480 infrared camera |
| SVO-Pro | `EuRoC.yaml` | `/svo/odometry` topic |
| OpenVINS | `EuRoC_openvins.yaml` | Tighter KF thresholds |
| RealSense T265 | `t265.yaml` | Fisheye; undistortion before features |

**Key limitation vs. ORB-SLAM3 frontend**: No 3D map points are sent (no local triangulation). The backend must operate with landmark-free keyframes only, using only pose graph information.

---

### 2.4 covins_backend — Server Backend

**Role**: The central server that receives keyframe streams from all agents, builds and maintains a globally consistent collaborative map, detects loops between agents, merges maps, and runs global optimizations.

#### 2.4.1 Server Thread Architecture

```
CovinsBackend (main thread)
│  ├─ TCP accept loop: one thread per new agent connection
│  ├─ ROS service: GlobalBundleAdjustment
│  ├─ ROS service: PoseGraphOptimization
│  ├─ ROS service: SaveMap / LoadMap / PruneMap
│  └─ Global state: MapManager, KeyframeDatabase, Vocabulary

Per-agent threads (spawned by AgentHandler):
│  ├─ Communicator thread: deserialize data → add to map
│  └─ PlaceRecognition thread: BoW → SE3 → loop/merge

MapManager thread (singleton):
│  └─ Merge queue processor: fuses maps from different agents
```

#### 2.4.2 Map Management and Checkout System

`MapManager` implements a **readers-writer lock** over a registry of named maps:

```
maps_: { client_id → MapInstance(Map*, usage_cnt) }
             usage_cnt:  0  = free
                        >0  = N shared readers
                        -1  = exclusively locked
```

- `CheckoutMapOrWait(client_id)`: acquire shared read access
- `CheckoutMapExclusiveOrWait(client_id)`: acquire exclusive write-lock (blocks all readers)
- `ReturnMap(client_id)`: release shared access
- `ReturnMapExclusive(client_id)`: release exclusive access

Multiple `Communicator` and `PlaceRecognition` threads simultaneously hold shared access. GBA, map merge, and save/load require exclusive access.

#### 2.4.3 Place Recognition Pipeline

Runs in `PlaceRecognition::Run()` thread, consuming keyframes one at a time.

**Stage 1 — Loop Candidate Detection (BoW)**:
```
kf_query
   │
   ├─ Compute minimum BoW score from covisibility neighbors × 0.8
   ├─ KeyframeDatabase::DetectCandidates():
   │   ├─ Inverted index lookup for shared visual words
   │   ├─ Optional: inter_map_matches_only (skip same-agent KFs)
   │   ├─ Filter: min common words ≥ 80% of max
   │   ├─ Filter: BoW similarity score ≥ threshold
   │   └─ Accumulate scores across covisibility groups (top-10 neighbors)
   └─ Covisibility consistency check across last 3 queries
```

**Stage 2 — Geometric Verification (SE3)**:
```
For each consistent candidate:
   ├─ Dense feature matching (LandmarkMatchingAlgorithm, threaded)
   ├─ RANSAC SE3: Se3Solver::projectiveAlignment()
   ├─ Ceres refinement: Optimization::OptimizeRelativePose()
   ├─ SearchByProjection + SearchBySE3 to expand inlier count
   └─ Accept if total_matches ≥ total_matches_thres
```

**Stage 3 — Loop Correction or Map Merge**:
```
if kf_match in same map as kf_query:
   ├─ Fuse duplicate landmarks between neighborhoods
   ├─ Add LoopConstraint(kf_query, kf_match, T_s1_s2)
   └─ PoseGraphOptimization()

else (inter-agent match — different maps):
   └─ MapManager::RegisterMerge(kf_query, kf_match, T_smatch_squery)
       └─ MapManager::PerformMerge() [exclusive lock on both maps]
           ├─ T_wmatch_wquery = T_w_smatch * T_smatch_squery * T_w_squery^-1
           └─ new Map(map_target, map_tofuse, T_wtarget_wtofuse)
               ├─ Copy all KFs and landmarks from both maps
               └─ Transform all poses/positions into target world frame
```

After stage 3: `mapmanager_->AddToDatabase(kf_query)` — adds KF to global BoW index for future queries.

#### 2.4.4 Pose Graph Optimization (Ceres)

`Optimization::PoseGraphOptimization()` — called after each intra-agent loop closure.

**Variables**: Each keyframe pose `T_ws` as a 7-vector (quaternion + translation). Extrinsics held fixed.

**Constraints**:
1. **Sequential (odometry) edges**: `SixDofBetweenError` between each KF and its successor using VIO relative poses. Weight: `(wt_kf_r, wt_kf_t)`.
2. **Extended neighbor edges** (optional): edges to up to 5 predecessors with decreasing weights.
3. **Loop closure edges**: `SixDofBetweenError` for each stored `LoopConstraint` using measured `T_s1_s2`. Optional Cauchy robust loss.

**Solver**: `SPARSE_SCHUR` linear solver + `DOGLEG` trust region. First KF fixed as gauge.

**Recovery**: Landmark positions corrected by transforming through reference KF's old-to-new pose change.

#### 2.4.5 Global Bundle Adjustment (Ceres)

`Optimization::GlobalBundleAdjustment()` — triggered by ROS service call. Jointly optimizes all keyframe poses and landmark positions across the entire collaborative map using reprojection error constraints.

#### 2.4.6 Backend Data Flow (Per Agent)

```
Agent TCP connection
   │
   ▼
Communicator::Run() loop
   ├─ CheckoutMapOrWait(client_id)
   ├─ ProcessBufferIn()            — read raw bytes from socket
   ├─ ProcessKeyframeMessages()    — MsgKeyframe → Keyframe*, add to Map
   ├─ ProcessLandmarkMessages()    — MsgLandmark → Landmark*, add to Map
   ├─ ProcessNewKeyframes():
   │   ├─ placerec_->InsertKeyframe(kf)    — feed place recognition
   │   ├─ Map::UpdateCovisibilityConnections(kf)
   │   └─ Compute landmark descriptors + normals
   ├─ LandmarkCulling()            — remove landmarks with <2 observations
   ├─ CollectDataForAgent()        — optionally send corrected poses back
   ├─ vis_->DrawMap(map)           — RViz visualization
   └─ ReturnMap(client_id)
```

---

## 3. End-to-End Data Flow

### 3.1 ORB-SLAM3 Frontend Path (original COVINS)

```
IMU + Camera
    │
    ▼
ORB-SLAM3 Tracking + LocalMapping
    │ After IMU initialization + N keyframes buffered
    ▼
Communicator::ProcessKfBuffer()
    ├─ KeyFrame::ConvertToMsg()
    │   ├─ Pose: T_sref_s (relative to previous KF, in IMU frame)
    │   ├─ Features: distorted/undistorted keypoints, AORS, descriptors
    │   ├─ Calibration: camera intrinsics, distortion, Tsc extrinsics, IMU noise
    │   ├─ IMU preintegration: per-measurement (dt, acc, gyro)
    │   └─ VIO state: velocity, accel bias, gyro bias
    └─ MapPoint::ConvertToMsg()
        ├─ 3D position in reference KF frame
        └─ Observations: (kf_id, client_id) → feature_index
    │
    ▼ PassDataBundle() → TCP → Server
    │
    ▼
Backend Communicator::ProcessKeyframeMessages()
    ├─ Create backend Keyframe from MsgKeyframe
    ├─ Re-integrate IMU preintegration with updated biases
    └─ Add to Map, covisibility graph, landmark database
    │
    ▼
PlaceRecognition
    ├─ BoW detection against global database (all agents)
    ├─ SE3 geometric verification
    └─ Loop closure (PGO) or Map Merge
```

### 3.2 COVINS-G Generic Frontend Path

```
External VIO (VINS-Fusion / T265 / SVO)
    │ /cam_odom (pose)  +  /camera/image_raw
    ▼
FrontendWrapper::imageCallbackTF()
    ├─ Keyframe decision: translation > t_min OR rotation > r_min
    ├─ ORB feature extraction (place recognition features)
    ├─ ORB or SIFT feature extraction (matching features)
    └─ convertToMsg():
        ├─ Pose: T_sref_s from external odometry
        ├─ Features: keypoints, descriptors
        ├─ Calibration: camera intrinsics
        └─ IMU data: zeros (no preintegration)
    │
    ▼ TCP → Server
    │
    ▼
Backend (same pipeline as above, but without IMU preintegration)
    └─ Operates on pose-graph + feature matches only
```

---

## 4. Key Algorithms

| Algorithm | Module | Implementation |
|-----------|--------|----------------|
| **ORB Feature Extraction** | orb_slam3, covins_frontend | Standard ORB; scale pyramid |
| **SIFT Feature Extraction** | covins_frontend | OpenCV SIFT, optional |
| **IMU Preintegration** | orb_slam3 | `ImuTypes::Preintegrated`; on-manifold integration |
| **VIO Initialization** | orb_slam3 | `LocalMapping::InitializeIMU()` — visual-inertial scale recovery |
| **Local Bundle Adjustment** | orb_slam3 | `Optimizer::LocalInertialBA()` / `LocalBundleAdjustment()` via g2o |
| **BoW Place Recognition** | covins_backend | DBoW2 inverted index; covisibility consistency check |
| **SE3 Estimation (RANSAC)** | covins_backend | `Se3Solver::projectiveAlignment()` |
| **Relative Pose Optimization** | covins_backend | Ceres; `robopt::SixDofBetweenError` bidirectional reprojection |
| **Map Merging** | covins_backend | Rigid-body transformation between world frames |
| **Pose Graph Optimization** | covins_backend | Ceres + `robopt`; sequential + loop closure edges |
| **Global Bundle Adjustment** | covins_backend | Ceres; joint pose + landmark optimization |

---

## 5. Configuration Files

| File | Controls |
|------|---------|
| `covins_comm/config/config_comm.yaml` | Server IP, port, max agents, BoW threshold, loop detection params |
| `orb_slam3/Examples/Monocular-Inertial/EuRoC.yaml` | Camera intrinsics, ORB params, IMU noise for EuRoC |
| `covins_frontend/config/EuRoC.yaml` | Camera intrinsics, KF thresholds, feature count for COVINS-G |
| `covins_frontend/config/t265.yaml` | Fisheye camera params for RealSense T265 |
| `covins_frontend/config/d455.yaml` | RealSense D455 infrared camera params |

---

## 6. COVINS vs COVINS-G Comparison

| Aspect | COVINS (orb_slam3) | COVINS-G (covins_frontend) |
|--------|-------------------|---------------------------|
| VIO source | Internal ORB-SLAM3 | Any external VIO |
| Feature extraction | ORB (by ORB-SLAM3) | Independent ORB or SIFT |
| IMU preintegration | Full (raw measurements sent) | None (zeros) |
| 3D landmarks | Full (with observations) | None |
| Local BA | Yes (before sending) | None |
| Keyframe decision | ORB-SLAM3 heuristic | Distance/angle threshold |
| Two feature sets | No (one ORB set) | Yes (PR set + matching set) |
| Backend operation | Full VI-SLAM + landmarks | Pose-graph only (features only) |
| Accuracy | Higher (full VIO pipeline) | Depends on external VIO quality |
| Integration effort | Requires ORB-SLAM3 | Plug-and-play with any VIO |

---

## 7. Notable Design Decisions

1. **Centralized collaborative map**: All agents share a single server. The server performs global optimization; agents do not synchronize directly with each other.

2. **Per-agent PlaceRecognition threads with shared global database**: Each new agent gets its own thread for place recognition, but all query the same global `KeyframeDatabase`. This enables inter-agent loop detection.

3. **Map checkout/return semantics**: Prevents races between communicator threads, place recognition, merges, and GBA. The MapManager is the single source of truth for map access.

4. **Keyframe culling disabled in ORB-SLAM3**: Ensures the server receives every keyframe the agent creates, maintaining a complete and consistent graph.

5. **IMU reintegration at backend**: Raw per-measurement IMU data is sent (not just preintegrated values) so the backend can refine integration with updated bias estimates.

6. **Generic frontend via T_sref_s relative poses**: COVINS-G avoids IMU preintegration by using only the relative pose between consecutive keyframes from the external VIO, making it agnostic to the underlying VIO implementation.
