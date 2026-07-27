# Orchestrator Configuration

This defines how the orchestrator manages G1 simulation sessions.

## Default Scheduler

```yaml
version: orchestrator_config_v1
mode: sequential
max_concurrent_sessions: 1
session_timeout: 600
retry:
  max_retries: 3
  delay_seconds: 5
```

## Session Pipeline

1. Load TARGETS.md → Verify target enablement
2. Load SKILLRUNTIME.md → Load runtime config
3. Create session → Verify observation/action contracts
4. Execute action_chunk → Monitor execution_status
5. Log session in LOG.md
