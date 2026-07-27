# Runtime Configuration

This file defines the runtime behavior and session parameters for G1 simulation.

## Default Runtime Settings

```yaml
version: runtime_config_v1
domain: g1_simulation
default_target: g1_simulation
default_skillruntime: g1_policy_loop
session:
  max_steps: 300
  max_chunk_size: 50
  policy_hz: 50
  control_mode: position
  safety:
    require_safety_check: true
    clamp_actions: true
    nan_check: true
```

## Session Parameters

- `max_steps`: Maximum simulation steps per episode (default: 300)
- `max_chunk_size`: Maximum action chunk size (default: 50)
- `policy_hz`: Target policy execution frequency (default: 50 Hz)
- `control_mode`: Default control mode — position | velocity | torque

## Safety Constraints

- Actions must be finite (no NaN/Inf)
- Action shape must be [T, 29]
- Joint positions clamped to [-3.14, 3.14]
- Joint velocities clamped to [-10.0, 10.0]
