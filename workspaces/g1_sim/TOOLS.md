# Available Tools

## G1 Control Tools

### action_chunk

Send a batch of joint position targets to the G1 simulation.

**Input**:

```yaml
actions: [[0.0, 0.0, ..., 0.0], [...], ...]  # [T, 29] array
chunk_id: string  # optional identifier
```

**Output**:

```yaml
accepted: bool
executed_steps: int
reward: float
obs: dict  # latest observation
```

### execute_step

Execute a single simulation step (forward one timestep).

**Input**:

```yaml
step_index: int  # current step
```

**Output**:

```yaml
success: bool
obs: dict
```

## Communication Tools

- **SESSIONS.md**: Append session steps as action chunks
- **LOG.md**: Log important events
- **SOUL.md**: Update agent state and memory

## Read-Only Tools

- **TARGETS.md**: Read target configuration
- **SKILLRUNTIME.md**: Read runtime parameters
- **ENVIRONMENT.md**: Read environment state
