# Runtime Skillruntimes — G1 MuJoCo Simulation

```yaml
version: runtime_skill_registry_v1
skillruntimes:
  - id: g1_policy_loop
    runtime: PolicySkillRuntime
    runtime_kind: policy
    loop_mode: rollout_episode_v1
    agent_exposure: constrained_target_tools
    supported_target_kinds:
      - simulation
      - real_robot
    supports_chunk: true
    policy_hz: 50
    default_replan_every: 1
    observation_contract:
      observation_type: multimodal
      empty_observation_allowed: false
      sensor_schema:
        joint_pos:   {kind: vector, shape: [29], dtype: float32}
        joint_vel:   {kind: vector, shape: [29], dtype: float32}
        joint_torque:{kind: vector, shape: [29], dtype: float32}
        imu_quat:    {kind: vector, shape: [4], dtype: float32}
        imu_acc:     {kind: vector, shape: [3], dtype: float32}
        imu_gyro:    {kind: vector, shape: [3], dtype: float32}
        base_pos:    {kind: vector, shape: [3], dtype: float32}
        base_vel:    {kind: vector, shape: [3], dtype: float32}
        camera_rgb:  {kind: image, shape: [240, 320, 3], dtype: uint8, layout: HWC}
        camera_depth:{kind: image, shape: [240, 320], dtype: uint8}
    action_contract:
      shape: [T, 29]
      dtype: float32
      control_mode: position
    target_tool_policy:
      expose:
        - action_chunk
        - execute_step
      forbidden: []
```
