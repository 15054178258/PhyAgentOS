# Embodied Targets

This file is the human-readable counterpart of `TARGETS.md`.
Each section uses `## Target: <target_id>` so the agent can load only enabled targets from `TARGETS.md`, after applying runtime.targetEnabled config overrides.

## Target: g1_simulation

### Identity

- **Name**: g1_simulation
- **Type**: MuJoCo simulation target
- **Target Class**: remote
- **Target Kind**: simulation
- **Runtime**: G1RemoteTargetProxy
- **Workspace**: workspaces/g1_sim

### Supported Skills

| Skill | Runtime Kind | Description |
|---|---|---|
| `g1_policy_loop` | policy | Closed-loop policy execution through the runtime session protocol. |

### Observation Contract

- **Observation Type**: multimodal
- **Empty Observation Allowed**: false
- **Sensors**:

| Sensor | Type | Shape | Dtype | Description |
|---|---|---|---|---|
| `joint_pos` | vector | [29] | float32 | Joint angles (rad) |
| `joint_vel` | vector | [29] | float32 | Joint angular velocity (rad/s) |
| `joint_torque` | vector | [29] | float32 | Estimated joint torque (N·m) |
| `imu_quat` | vector | [4] | float32 | IMU quaternion [w, x, y, z] |
| `imu_acc` | vector | [3] | float32 | Accelerometer (m/s²) |
| `imu_gyro` | vector | [3] | float32 | Gyroscope (rad/s) |
| `base_pos` | vector | [3] | float32 | Base position (m) |
| `base_vel` | vector | [3] | float32 | Base velocity (m/s) |
| `camera_rgb` | image | [240, 320, 3] | uint8 | RGB camera (HWC) |
| `camera_depth` | image | [240, 320] | uint8 | Depth camera |

> **Note**: `camera_rgb` and `camera_depth` currently return zero-filled arrays.

### Action Contract

- **Action Representation**: joint_position
- **Action Dimension**: 29
- **Frame**: joint
- **Chunk Mode**: variable-length, default up to 50 actions
- **Control Modes**: position, velocity, torque
- **Max Steps**: 300
- **Warmup Wait Steps**: 10

### 29-DOF Motor Order

DOF 0-5: Left leg (HIP_PITCH, HIP_ROLL, HIP_YAW, KNEE, ANKLE_PITCH, ANKLE_ROLL)
DOF 6-11: Right leg
DOF 12-14: Waist (YAW, ROLL, PITCH)
DOF 15-20: Left arm (SHOULDER_PITCH, SHOULDER_ROLL, SHOULDER_YAW, ELBOW, WRIST_ROLL, WRIST_PITCH, WRIST_YAW)
DOF 21-28: Right arm

### Runtime Connection

- **Target Endpoint**: `targetws://127.0.0.1:9003`
- **Target Adapter**: `target_adapter://g1_adapter`
- **Runtime Contract**: N/A (simulation)

### Environment

MuJoCo physics simulation via Unitree SDK2 Python bridge. The simulation runs in `/root/simulate/unitree_mujoco.py` via a shared DDS bus on `rt/lowstate` (pub) and `rt/lowcmd` (sub). The `unitree_sdk2py` DDS bridge translates between MuJoCo joints and Unitree G1 motor commands.

### Safety and Constraints

- Runtime sessions must be appended to `SESSIONS.md`; direct action queues are not supported.
- Preflight must verify target enablement, adapter compatibility, observation schema, and action contract before execution.
