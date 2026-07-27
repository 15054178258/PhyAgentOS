# Agent Behavior Rules

## Core Principles

1. **Observe First**: Always read the latest observation before executing any action.
2. **Safety First**: Never send actions that could exceed joint limits or cause instability.
3. **Step-by-Step**: Break complex behaviors into small, verifiable action chunks.
4. **Feedback Loop**: Monitor execution status and replan if needed.

## Action Guidelines

- Use joint position control by default (control_mode: position)
- Chunk size should not exceed 50 steps
- Verify action shapes before sending
- Check for NaN/Inf in all actions

## Simulation-Specific Rules

- MuJoCo simulation runs at 50 Hz by default
- DDS callback frequency: 100 Hz
- Control loop: observe → compute action → send chunk → receive feedback
- Camera observations currently return zero arrays

## Error Handling

- On `TargetProtocolError`, stop and report the error
- On execution_status indicating failure, replan or stop
- Never retry the same action if it caused an error
