# Runtime Targets — G1 MuJoCo Simulation

```yaml
version: runtime_target_registry_v1
targets:
  - id: g1_simulation
    target_class: remote
    target_kind: simulation
    embodiment: g1
    enabled: true
    workspace: workspaces/g1_sim
    supported_skillruntimes:
      - g1_policy_loop
    runtime:
      target_runtime: G1RemoteTargetProxy
      target_endpoint: targetws://127.0.0.1:9003
      target_adapter: target_adapter://g1_adapter
      runtime_contract_ref: null
    observation:
      observation_type: multimodal
      empty_observation_allowed: false
      sensor_schema:
        joint_pos:   {shape: [29], dtype: float32}
        joint_vel:   {shape: [29], dtype: float32}
        joint_torque:{shape: [29], dtype: float32}
        imu_quat:    {shape: [4], dtype: float32}
        imu_acc:     {shape: [3], dtype: float32}
        imu_gyro:    {shape: [3], dtype: float32}
        base_pos:    {shape: [3], dtype: float32}
        base_vel:    {shape: [3], dtype: float32}
        camera_rgb:  {shape: [240, 320, 3], dtype: uint8}
        camera_depth:{shape: [240, 320], dtype: uint8}
    action_contract:
      id: g1_29dof_joint_position_v1
      shape: [T, 29]
      dtype: float32
      frame: joint
      control_mode: position
    support_info:
      target_info:
        robot: G1 Humanoid Robot (Unitree)
        dof: 29
        control_modes: [position, velocity, torque]
      target_endpoint: targetws://127.0.0.1:9003
      target_adapter: target_adapter://g1_adapter
      runtime_contract_ref: null
    config:
      control_mode: position
      max_steps: 300
      max_chunk_size: 50
      domain_id: 1
      interface: lo
      num_steps_wait: 10
```
