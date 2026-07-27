"""G1 remote target proxy – light variant over generic RemoteTargetProxy."""

from __future__ import annotations

from typing import Any

from PhyAgentOS.runtime.targets.remote.proxy import RemoteTargetProxy


class G1RemoteTargetProxy(RemoteTargetProxy):
    """G1-specific proxy with action-shape validation."""

    DEFAULT_CONFIG: dict[str, Any] = {
        "max_chunk_size": 50,
        "max_steps": 300,
        "num_steps_wait": 10,
        "domain_id": 1,
        "interface": "lo",
        "control_mode": "position",
        "action_dim": 29,
    }

    def __init__(self, client, *, config: dict[str, Any] | None = None):
        from PhyAgentOS.runtime.watchdog.errors import TargetProtocolError

        merged = {**self.DEFAULT_CONFIG, **(config or {})}
        super().__init__(client, config=merged)
        self._TargetProtocolError = TargetProtocolError

    def action_chunk(self, executable_action_chunk: dict[str, Any]) -> dict[str, Any]:
        import numpy as np

        actions = np.asarray(executable_action_chunk.get("actions"), dtype=np.float32)
        if actions.ndim != 2:
            raise self._TargetProtocolError(
                "G1 actions must have shape [T,A], got %s" % (actions.shape,)
            )
        if actions.shape[1] != 29:
            raise self._TargetProtocolError(
                "G1 action shape mismatch: expected [T,29], got %s" % (actions.shape,)
            )
        if not np.isfinite(actions).all():
            raise self._TargetProtocolError("G1 actions contain NaN or Inf")
        max_chunk = int(self.config.get("max_chunk_size", self.DEFAULT_CONFIG["max_chunk_size"]))
        if actions.shape[0] > max_chunk:
            raise self._TargetProtocolError(
                "G1 action chunk too large: %d > %d" % (actions.shape[0], max_chunk)
            )
        updated = dict(executable_action_chunk)
        updated["actions"] = np.ascontiguousarray(actions, dtype=np.float32)
        return super().action_chunk(updated)

    def _with_g1_config(self, session_ctx: dict[str, Any]) -> dict[str, Any]:
        metadata = dict(session_ctx.get("metadata", {}))
        g1_config = {**self.DEFAULT_CONFIG, **self.config, **metadata.get("g1", {})}
        metadata["g1"] = g1_config
        return {**session_ctx, "metadata": metadata, "g1": g1_config}

    def configure_session(self, session_ctx: dict[str, Any]) -> dict[str, Any]:
        return super().configure_session(self._with_g1_config(session_ctx))

    def reset(self, session_ctx: dict[str, Any]) -> dict[str, Any]:
        return super().reset(self._with_g1_config(session_ctx))
