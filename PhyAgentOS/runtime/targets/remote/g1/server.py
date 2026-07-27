"""Standalone TargetWS server backed by Unitree G1 MuJoCo simulation.

Runs in the SAME Docker container as ``unitree_mujoco.py``.  Unlike the
``unitree_mujoco.py`` subprocess model used by LIBERO, the G1 simulation *already*
owns the DDS bus (publishes ``rt/lowstate``, subscribes to ``rt/lowcmd``).
This server simply joins those existing DDS channels and exposes a
TargetWS RPC endpoint on top.

Usage pattern (inside Docker):

  # Terminal 1: start the MuJoCo physics sim (already DDS-aware)
  cd /root && python3 simulate/unitree_mujoco.py

  # Terminal 2: start this TargetWS server (reads same DDS channels)
  python3 -m PhyAgentOS.runtime.targets.remote.g1.server \
      --host 0.0.0.0 --port 9003 \
      --max-steps 300 --num-steps-wait 10

The server is self-contained: it does NOT import the PhyAgentOS package
(that would pull pydantic / py3.10+ syntax into the py3.8 Docker image).
It speaks the same msgpack-over-WebSocket wire format as libero/server.py.
"""

from __future__ import annotations

import argparse
import asyncio
import functools
import os
import signal
import subprocess
import sys
import time
import traceback
from typing import Any, Dict, List, Optional

import numpy as np

import msgpack

# ── RPC version must match PhyAgentOS RuntimeEnvelope ────────────────────
RPC_VERSION = "phyagentos.runtime_rpc.v1"

WEBSOCKET_KEEPALIVE_DISABLED = {
    "ping_interval": None,
    "ping_timeout": None,
}

# ── G1 29-DOF motor order from g1_joint_index_dds.md ────────────────────
G1_29DOF_JOINT_NAMES = [
    "L_LEG_HIP_PITCH", "L_LEG_HIP_ROLL", "L_LEG_HIP_YAW", "L_LEG_KNEE",
    "L_LEG_ANKLE_PITCH", "L_LEG_ANKLE_ROLL",
    "R_LEG_HIP_PITCH", "R_LEG_HIP_ROLL", "R_LEG_HIP_YAW", "R_LEG_KNEE",
    "R_LEG_ANKLE_PITCH", "R_LEG_ANKLE_ROLL",
    "WAIST_YAW", "WAIST_ROLL", "WAIST_PITCH",
    "L_SHOULDER_PITCH", "L_SHOULDER_ROLL", "L_SHOULDER_YAW", "L_ELBOW",
    "L_WRIST_ROLL", "L_WRIST_PITCH", "L_WRIST_YAW",
    "R_SHOULDER_PITCH", "R_SHOULDER_ROLL", "R_SHOULDER_YAW", "R_ELBOW",
    "R_WRIST_ROLL", "R_WRIST_PITCH", "R_WRIST_YAW",
]

JOINT_NAMES_TO_IDL_IDX = {v.lower().replace("_", ""): i for i, v in enumerate(G1_29DOF_JOINT_NAMES)}


# ========================================================================
# msgpack wire codec (byte-compatible with PhyAgentOS msgpack_codec)
# ========================================================================

def _pack_array(obj: Any) -> Any:
    if isinstance(obj, (np.ndarray, np.generic)) and obj.dtype.kind in ("V", "O", "c"):
        raise ValueError("Unsupported dtype: %s" % obj.dtype)
    if isinstance(obj, np.ndarray):
        return {
            "__ndarray__": True,
            "data": obj.tobytes(),
            "dtype": obj.dtype.str,
            "shape": obj.shape,
        }
    if isinstance(obj, np.generic):
        return {"__npgeneric__": True, "data": obj.item(), "dtype": obj.dtype.str}
    return obj


def _unpack_array(obj: Any) -> Any:
    if not isinstance(obj, dict):
        return obj
    is_ndarray = obj.get("__ndarray__") or obj.get(b"__ndarray__")
    is_npgeneric = obj.get("__npgeneric__") or obj.get(b"__npgeneric__")
    if is_ndarray:
        data = obj.get("data") or obj.get(b"data")
        if isinstance(data, str):
            data = data.encode("latin1")
        return np.ndarray(
            buffer=data,
            dtype=np.dtype(obj.get("dtype") or obj.get(b"dtype")),
            shape=obj.get("shape") or obj.get(b"shape"),
        )
    if is_npgeneric:
        data = obj.get("data") or obj.get(b"data")
        dtype = obj.get("dtype") or obj.get(b"dtype")
        return np.dtype(dtype).type(data)
    return obj


def _packb(payload: Any) -> bytes:
    return msgpack.packb(payload, use_bin_type=True, default=_pack_array)


def _unpackb(data: bytes) -> Any:
    return msgpack.unpackb(data, raw=False, object_hook=_unpack_array)


def _make_response(request: Dict[str, Any], response_type: str, payload: Dict[str, Any]) -> bytes:
    return _packb({
        "version": RPC_VERSION,
        "type": response_type,
        "session_id": request.get("session_id"),
        "target_id": request.get("target_id"),
        "skillruntime_id": request.get("skillruntime_id"),
        "episode_id": request.get("episode_id"),
        "seq": int(request.get("seq", 0)),
        "timestamp_ns": time.time_ns(),
        "trace_id": request.get("trace_id"),
        "payload": payload,
    })


def status(msg: str) -> None:
    print("[g1-target] %s" % msg, flush=True)


# ========================================================================
# DDS helper – thin wrapper around unitree_sdk2py
# ========================================================================

class _G1DDS:
    """Thin DDS subscriber/publisher for G1 simulation.

    Connects to the *same* DDS channels that a running
    ``unitree_mujoco.py`` process already uses.
    """

    def __init__(self):
        self._running = False
        self._low_state = None
        self._sport_state = None

    # ── public ──────────────────────────────────────────────────────────

    def init(self, domain_id: int = 1, interface: str = "lo"):
        """Create all Subscribers/Publishers.  Must be called before any read/write."""
        try:
            from unitree_sdk2py.core.channel import (
                ChannelFactoryInitialize,
                ChannelPublisher,
                ChannelSubscriber,
            )

            # G1 uses the HG (heavy-gear) IDL, not the Go IDL
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import (
                LowCmd_,
                LowState_,
                SportModeState_,
            )
            from unitree_sdk2py.idl.default import (
                unitree_hg_msg_dds__LowState_,
            )

            ChannelFactoryInitialize(domain_id, interface)

            # Subscribe to low state (joint pos/vel/torque + IMU)
            self._low_state = unitree_hg_msg_dds__LowState_()
            self._sub_low = ChannelSubscriber("rt/lowstate", LowState_)
            self._sub_low.Init(self._on_low_state, 100)

            # Subscribe to sport mode state (base position/velocity)
            self._sport_state = None
            self._sub_sport = ChannelSubscriber("rt/sportmodestate", SportModeState_)
            self._sub_sport.Init(self._on_sport_state, 10)

            # Publisher for low command (joint torques/positions)
            self._pub_low = ChannelPublisher("rt/lowcmd", LowCmd_)
            self._pub_low.Init()

            self._running = True
            status("DDS ready (domain=%d, iface=%s)" % (domain_id, interface))

        except Exception as exc:
            raise TargetProtocolError("DDS init failed: %s" % exc) from exc

    # ── publish ─────────────────────────────────────────────────────────

    def publish_low_cmd(self, msg: LowCmd_):
        """Send joint commands to the simulation."""
        if not self._running:
            return
        try:
            self._pub_low.Write(msg)
        except Exception as exc:
            status("DDS publish_low_cmd error: %s" % exc)

    # ── read ────────────────────────────────────────────────────────────

    def get_low_state(self) -> Optional[Any]:
        return self._low_state

    def get_sport_state(self) -> Optional[Any]:
        return self._sport_state

    # ── callbacks (called by unitree_sdk2py background thread) ──────────

    def _on_low_state(self, msg: Any):
        self._low_state = msg

    def _on_sport_state(self, msg: Any):
        self._sport_state = msg


# ========================================================================
# G1 TargetWS Runtime
# ========================================================================

G1_DEFAULT_CONFIG: Dict[str, Any] = {
    "max_chunk_size": 50,
    "max_steps": 300,
    "num_steps_wait": 10,
    "domain_id": 1,
    "interface": "lo",
    "control_mode": "position",
}


class G1TargetWSRuntime:
    """G1 MuJoCo simulation runtime for the PhyAgentOS TargetWS protocol.

    **Important**: this class does *not* spawn ``unitree_mujoco.py``.
    It expects the simulation to already be running in the same container
    (same DDS domain).  The server process simply attaches to the DDS bus
    and talks via the same topics.
    """

    # ── lifecycle hooks ────────────────────────────────────────────────

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        self.config = dict(G1_DEFAULT_CONFIG)
        self.config.update(config or {})

        self.session_id: Optional[str] = None
        self.step_idx: int = 0
        self.success: bool = False
        self.done: bool = False
        self._total_reward: float = 0.0
        self._episode_chunks: List[Dict[str, Any]] = []
        self._last_obs: Optional[Dict[str, Any]] = None
        self._last_status: Dict[str, Any] = {
            "accepted": True,
            "safety_status": "idle",
            "executed_steps": 0,
        }

        self._dds: Optional[_G1DDS] = None
        self._dds_initialized = False
        self._process: Optional[subprocess.Popen] = None

        self._default_kp = 50.0
        self._default_kd = 5.0

    def _ensure_dds(self) -> None:
        """Create DDS connection (idempotent)."""
        if self._dds_initialized:
            return
        try:
            self._dds = _G1DDS()
            self._dds.init(
                domain_id=int(self.config.get("domain_id", 1)),
                interface=str(self.config.get("interface", "lo")),
            )
            self._dds_initialized = True
        except Exception as exc:
            status("DDS init skipped: %s – will use synthetic observations" % exc)
            self._dds = None

    # ── describe ───────────────────────────────────────────────────────

    def describe(self) -> Dict[str, Any]:
        return {
            "runtime": "G1TargetWSRuntime",
            "robot": "g1_29dof",
            "dof": 29,
            "task_capabilities": [
                "standing", "walking", "arm_manipulation",
                "object_grasping", "wave", "point",
            ],
            "observation_schema": {
                "joint_pos": {"dtype": "float32", "shape": [29]},
                "joint_vel": {"dtype": "float32", "shape": [29]},
                "joint_torque": {"dtype": "float32", "shape": [29]},
                "imu_quat": {"dtype": "float32", "shape": [4]},
                "imu_acc": {"dtype": "float32", "shape": [3]},
                "imu_gyro": {"dtype": "float32", "shape": [3]},
                "base_pos": {"dtype": "float32", "shape": [3]},
                "base_vel": {"dtype": "float32", "shape": [3]},
                "camera_rgb": {"dtype": "uint8", "layout": "HWC", "shape": [240, 320, 3]},
                "camera_depth": {"dtype": "uint8", "layout": "HW", "shape": [240, 320]},
            },
            "action_contract": {
                "id": "g1_29dof_joint_position_v1",
                "shape": ["T", 29],
                "dtype": "float32",
                "frame": "joint",
                "control_mode": str(self.config.get("control_mode", "position")),
                "max_chunk_size": int(self.config.get("max_chunk_size")),
            },
            "benchmark_capabilities": [{
                "benchmark_id": "unitree_g1",
                "suites": ["g1_motion_benchmark", "g1_navigation"],
                "execution_modes": [
                    {"mode": "policy_loop", "interface": "rollout_episode_v1",
                     "reset_owner": "session_runner"},
                ],
            }],
        }

    # ── session hooks ──────────────────────────────────────────────────

    def configure_session(self, ctx: Dict[str, Any]) -> Dict[str, Any]:
        self.session_id = ctx.get("session_id", self.session_id)
        self.config.update(ctx.get("g1", {}))
        status("configured session=%s %s" % (self.session_id or "<none>", self._short_config()))
        return {
            "configured": True,
            "session_id": self.session_id,
            "g1": self._g1_meta(),
        }

    def start_session(self, ctx: Dict[str, Any]) -> Dict[str, Any]:
        self.session_id = ctx.get("session_id", self.session_id)
        return {"started": True, "session_id": self.session_id, "g1": self._g1_meta()}

    def reset(self, ctx: Dict[str, Any]) -> Dict[str, Any]:
        self.session_id = ctx.get("session_id", self.session_id)
        self.config.update(ctx.get("g1", {}))
        status("reset requested session=%s %s" % (self.session_id or "<none>", self._short_config()))

        self._ensure_dds()
        self._send_zero_torque()

        # settle
        for _ in range(int(self.config.get("num_steps_wait", 10))):
            time.sleep(0.01)
            if self._dds:
                time.sleep(0.01)  # allow DDS callback drain

        self.step_idx = 0
        self.success = False
        self.done = False
        self._total_reward = 0.0
        self._episode_chunks = []
        self._last_status = {
            "accepted": True, "safety_status": "ok", "executed_steps": 0,
            "target_step_index": 0, "success": False, "done": False, "reward": 0.0,
        }
        # wait a frame for DDS to have real data
        if self._dds:
            time.sleep(0.02)
        self._last_obs = self._build_obs()
        return self._last_obs

    def observe(self, payload: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        if self._last_obs is None:
            raise TargetProtocolError("G1 observe before reset")
        return self._last_obs

    # ── action_chunk ───────────────────────────────────────────────────

    def action_chunk(self, chunk: Dict[str, Any]) -> Dict[str, Any]:
        actions = np.asarray(chunk.get("actions"), dtype=np.float32)
        if actions.ndim != 2 or actions.shape[1] != 29:
            raise TargetProtocolError("G1 expected actions [T,29], got %s" % (actions.shape,))
        if actions.shape[0] > int(self.config.get("max_chunk_size",
                                                   G1_DEFAULT_CONFIG["max_chunk_size"])):
            raise TargetProtocolError("G1 action chunk too large: %d" % actions.shape[0])
        if not np.isfinite(actions).all():
            raise TargetProtocolError("G1 actions contain NaN or Inf")

        max_steps = int(self.config.get("max_steps", 300))
        reward = 0.0
        first_step = self.step_idx + 1
        mode = str(self.config.get("control_mode", "position"))

        for step_action in actions:
            if mode == "position":
                self._send_joint_pos(step_action)
            elif mode == "velocity":
                self._send_joint_vel(step_action)
            else:
                self._send_joint_torque(step_action)

            if self._dds:
                time.sleep(0.01)

            self.step_idx += 1
            # simple reward: keep joint pos near zero (default standing)
            reward -= float(np.sum(np.square(step_action)))

            if self.step_idx >= max_steps:
                self.done = True
                break

        self._total_reward += reward
        self._last_obs = self._build_obs()

        executed = max(0, self.step_idx - first_step + 1)
        self._episode_chunks.append({
            "chunk_id": chunk.get("chunk_id", "g1_chunk"),
            "first_step": first_step, "executed_steps": executed,
            "requested_steps": int(actions.shape[0]),
            "reward": reward, "success": bool(self.success), "done": bool(self.done),
            "action_shape": [int(actions.shape[0]), 29],
        })

        self._last_status = {
            "chunk_id": chunk.get("chunk_id", "g1_chunk"),
            "accepted": True, "buffered_steps": 0,
            "executed_steps": self.step_idx,
            "target_step_index": self.step_idx,
            "need_replan": not self.success,
            "safety_status": "ok", "success": bool(self.success),
            "done": bool(self.done), "reward": reward,
            "obs": self._last_obs, "g1": self._g1_meta(),
            "episode_summary": self._episode_summary(),
        }
        return dict(self._last_status)

    # ── status / cancel / close ────────────────────────────────────────

    def execution_status(self) -> Dict[str, Any]:
        return dict(self._last_status)

    def cancel(self, reason: str) -> Dict[str, Any]:
        self._last_status["cancelled"] = True
        self._last_status["cancel_reason"] = reason
        self._send_zero_torque()
        self._cleanup()
        return {"cancelled": True, "reason": reason}

    def close(self) -> Dict[str, Any]:
        self._cleanup()
        status("G1 runtime closed")
        return {"closed": True}

    # ── private helpers ────────────────────────────────────────────────

    def _send_zero_torque(self):
        """Safety: send zero-torque command to release motors (brake off)."""
        if not self._dds:
            return
        try:
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, JointCmd_
            num = 35
            mc = [JointCmd_() for _ in range(num)]
            for i in range(num):
                mc[i].mode = 0
                mc[i].q = 0.0
                mc[i].kp = 0.0
                mc[i].kd = 0.0
                mc[i].dq = 0.0
                mc[i].tau = 0.0
            self._dds.publish_low_cmd(LowCmd_())
        except Exception:
            pass

    def _send_joint_pos(self, target: np.ndarray):
        if not self._dds:
            return
        try:
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, JointCmd_
            mc = [JointCmd_() for _ in range(35)]
            for i in range(min(len(target), 29)):
                mc[i].mode = 0
                mc[i].q = float(target[i])
                mc[i].kp = self._default_kp
                mc[i].kd = self._default_kd
                mc[i].dq = 0.0
                mc[i].tau = 0.0
            msg = LowCmd_()
            msg.motor_cmd = mc
            self._dds.publish_low_cmd(msg)
        except Exception as exc:
            status("send_joint_pos error: %s" % exc)

    def _send_joint_vel(self, target: np.ndarray):
        if not self._dds:
            return
        try:
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, JointCmd_
            mc = [JointCmd_() for _ in range(35)]
            for i in range(min(len(target), 29)):
                mc[i].mode = 1
                mc[i].q = 0.0
                mc[i].kp = 0.0
                mc[i].kd = 5.0
                mc[i].dq = float(target[i])
                mc[i].tau = 0.0
            msg = LowCmd_()
            msg.motor_cmd = mc
            self._dds.publish_low_cmd(msg)
        except Exception as exc:
            status("send_joint_vel error: %s" % exc)

    def _send_joint_torque(self, target: np.ndarray):
        if not self._dds:
            return
        try:
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, JointCmd_
            mc = [JointCmd_() for _ in range(35)]
            for i in range(min(len(target), 29)):
                mc[i].mode = -1  # torque mode
                mc[i].q = 0.0
                mc[i].kp = 0.0
                mc[i].kd = 0.0
                mc[i].dq = 0.0
                mc[i].tau = float(target[i])
            msg = LowCmd_()
            msg.motor_cmd = mc
            self._dds.publish_low_cmd(msg)
        except Exception as exc:
            status("send_joint_torque error: %s" % exc)

    # ── observation builders ───────────────────────────────────────────

    def _build_obs(self) -> Dict[str, Any]:
        if self._dds and self._dds.get_low_state() is not None:
            return self._parse_low(self._dds.get_low_state())
        return self._default_obs()

    def _parse_low(self, state) -> Dict[str, Any]:
        joint_pos = np.zeros(29, dtype=np.float32)
        joint_vel = np.zeros(29, dtype=np.float32)
        joint_torque = np.zeros(29, dtype=np.float32)
        try:
            ms = state.motor_state
            for i in range(min(len(ms), 29)):
                joint_pos[i] = float(ms[i].q)
                joint_vel[i] = float(ms[i].dq)
                joint_torque[i] = float(ms[i].tau_est)
        except Exception:
            pass

        imu_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
        imu_acc = np.zeros(3, dtype=np.float32)
        imu_gyro = np.zeros(3, dtype=np.float32)
        try:
            imu = state.imu_state
            imu_quat = np.array(imu.quaternion, dtype=np.float32)
            imu_acc = np.array(imu.accelerometer, dtype=np.float32)
            imu_gyro = np.array(imu.gyroscope, dtype=np.float32)
        except Exception:
            pass

        base_pos = np.zeros(3, dtype=np.float32)
        base_vel = np.zeros(3, dtype=np.float32)
        try:
            sp = self._dds.get_sport_state()
            if sp is not None:
                base_pos = np.array(sp.position[:3], dtype=np.float32)
                base_vel = np.array(sp.velocity[:3], dtype=np.float32)
        except Exception:
            pass

        return {
            "joint_pos": joint_pos, "joint_vel": joint_vel,
            "joint_torque": joint_torque,
            "imu_quat": imu_quat, "imu_acc": imu_acc, "imu_gyro": imu_gyro,
            "base_pos": base_pos, "base_vel": base_vel,
            "camera_rgb": np.zeros((240, 320, 3), dtype=np.uint8),
            "camera_depth": np.zeros((240, 320), dtype=np.uint8),
        }

    def _default_obs(self) -> Dict[str, Any]:
        return {
            "joint_pos": np.zeros(29, dtype=np.float32),
            "joint_vel": np.zeros(29, dtype=np.float32),
            "joint_torque": np.zeros(29, dtype=np.float32),
            "imu_quat": np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
            "imu_acc": np.zeros(3, dtype=np.float32),
            "imu_gyro": np.zeros(3, dtype=np.float32),
            "base_pos": np.zeros(3, dtype=np.float32),
            "base_vel": np.zeros(3, dtype=np.float32),
            "camera_rgb": np.zeros((240, 320, 3), dtype=np.uint8),
            "camera_depth": np.zeros((240, 320), dtype=np.uint8),
        }

    # ── metadata helpers ───────────────────────────────────────────────

    def _g1_meta(self) -> Dict[str, Any]:
        return {
            "robot": "g1", "dof": 29, "step_index": self.step_idx,
            "control_mode": str(self.config.get("control_mode", "position")),
            "success": self.success,
        }

    def _short_config(self) -> str:
        return (
            "g1_29dof mode=%s steps=%d domain=%d"
            % (self.config.get("control_mode", "position"),
               self.config.get("max_steps", 300), self.config.get("domain_id", 1))
        )

    def _episode_summary(self) -> Dict[str, Any]:
        return {
            "robot": "g1_29dof", "dof": 29,
            "target_step_index": self.step_idx,
            "success": bool(self.success), "done": bool(self.done),
            "total_reward": float(self._total_reward),
            "num_action_chunks": len(self._episode_chunks),
            "chunks": list(self._episode_chunks),
        }

    def _cleanup(self):
        self._send_zero_torque()
        self._dds = None
        self._dds_initialized = False
        if self._process is not None:
            try:
                self._process.terminate()
                self._process.wait(timeout=3)
            except Exception:
                try:
                    self._process.kill()
                except Exception:
                    pass
            self._process = None


# ========================================================================
# WebSocket RPC handler
# ========================================================================

# Request → method mapping.  Values are (async_flag, response_type).


async def _dispatch(request: Dict[str, Any], rt: G1TargetWSRuntime) -> Dict[str, Any]:
    """Return a *plain* payload dict (NOT wrapped)."""
    msg_type = request.get("type", "")
    payload = request.get("payload", {})

    dispatch_map = {
        "target.describe": ("describe", "target.describe"),
        "target.configure_session": ("configure_session", "target.configure_session"),
        "target.start_session": ("start_session", "target.start_session"),
        "target.reset": ("reset", "target.observation"),
        "target.observe": ("observe", "target.observation"),
        "target.action_chunk": ("action_chunk", "target.action_chunk"),
        "target.execution_status": ("execution_status", "target.execution_status"),
        "target.cancel": (None, "target.cancel"),
        "target.close": ("close", "target.close"),
    }

    if msg_type not in dispatch_map:
        raise TargetProtocolError("unsupported request type: %s" % msg_type)

    return _route(msg_type, payload, dispatch_map[msg_type], rt)


def _route(
    msg_type: str,
    payload: Dict[str, Any],
    mapping: tuple,
    rt: G1TargetWSRuntime,
) -> Dict[str, Any]:
    method_name, response_type = mapping

    if method_name is None:
        # Special handling for cancel
        if msg_type == "target.cancel":
            reason = payload.get("reason", "cancelled by client")
            return rt.cancel(reason)
        return {}

    method = getattr(rt, method_name, None)
    if method is None:
        raise TargetProtocolError("runtime has no method: %s" % method_name)

    # Methods that accept a payload arg
    arg_methods = {
        "configure_session", "start_session", "reset", "observe",
        "action_chunk", "close", "execution_status",
    }
    if msg_type in arg_methods:
        return method(payload)
    else:
        return method()


async def _ws_handler(websocket, rt: G1TargetWSRuntime):
    status("WebSocket connected")
    try:
        while True:
            data = await asyncio.wait_for(websocket.recv(), timeout=300)
            request = _unpackb(data)
            msg_type = request.get("type", "")

            try:
                plain_payload = await _dispatch(request, rt)
                response_bytes = _make_response(request, msg_type, plain_payload)
            except TargetProtocolError as exc:
                response_bytes = _make_response(request, "runtime.error", {
                    "error_code": type(exc).__name__,
                    "message": str(exc),
                })
            except Exception as exc:
                status("RPC error: %s\n%s" % (exc, traceback.format_exc()))
                response_bytes = _make_response(request, "runtime.error", {
                    "error_code": "INTERNAL_ERROR",
                    "message": str(exc),
                })

            await websocket.send(response_bytes)
    except asyncio.TimeoutError:
        status("WebSocket timeout")
    except Exception as exc:
        status("WebSocket error: %s" % exc)


# ========================================================================
# Main
# ========================================================================

def main():
    import websockets

    parser = argparse.ArgumentParser(description="G1 TargetWS Server")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=9003)
    parser.add_argument("--max-steps", type=int, default=300)
    parser.add_argument("--num-steps-wait", type=int, default=10)
    parser.add_argument("--control-mode", default="position")
    parser.add_argument("--domain-id", type=int, default=1)
    args = parser.parse_args()

    config = {
        "max_steps": args.max_steps,
        "num_steps_wait": args.num_steps_wait,
        "control_mode": args.control_mode,
        "domain_id": args.domain_id,
    }

    rt = G1TargetWSRuntime(config=config)
    status("G1 TargetWS server %s:%d" % (args.host, args.port))

    async def serve():
        async with websockets.serve(
            functools.partial(_ws_handler, rt=rt),
            args.host, args.port,
            **WEBSOCKET_KEEPALIVE_DISABLED,
        ):
            status("ready")
            await asyncio.Future()

    try:
        asyncio.run(serve())
    except KeyboardInterrupt:
        pass
    finally:
        rt.close()
        status("shutdown")


if __name__ == "__main__":
    main()
