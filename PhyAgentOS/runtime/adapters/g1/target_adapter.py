"""Target adapter for Unitree G1 joint-space observations."""

from __future__ import annotations

from typing import Any

import numpy as np

from PhyAgentOS.runtime.adapters.base import BaseTargetAdapter
from PhyAgentOS.runtime.watchdog.errors import AdapterError


class G1TargetAdapter(BaseTargetAdapter):
    """Convert G1 raw observations to PhyAgentOS runtime observations."""

    def output_observation_contract(self) -> dict[str, Any]:
        return {
            "observation_type": "multimodal",
            "sensors": {
                "joint_pos": {"kind": "vector", "dtype": "float32", "shape": [29]},
                "joint_vel": {"kind": "vector", "dtype": "float32", "shape": [29]},
                "joint_torque": {"kind": "vector", "dtype": "float32", "shape": [29]},
                "imu_quat": {"kind": "vector", "dtype": "float32", "shape": [4]},
                "imu_acc": {"kind": "vector", "dtype": "float32", "shape": [3]},
                "imu_gyro": {"kind": "vector", "dtype": "float32", "shape": [3]},
                "camera_rgb": {"kind": "image", "dtype": "uint8", "layout": "HWC"},
            },
        }

    def input_action_contract(self) -> dict[str, Any]:
        return {
            "actions": {"dtype": "float32", "shape": ["T", 29]},
            "control_mode": "joint_position",
        }

    def to_runtime_observation(
        self, raw_obs: dict[str, Any], target_info: dict[str, Any]
    ) -> dict[str, Any]:
        try:
            joint_pos = np.asarray(raw_obs.get("joint_pos"), dtype=np.float32)
            joint_vel = np.asarray(raw_obs.get("joint_vel"), dtype=np.float32)
            joint_torque = np.asarray(raw_obs.get("joint_torque"), dtype=np.float32)
            imu_quat = np.asarray(raw_obs.get("imu_quat"), dtype=np.float32)
            imu_acc = np.asarray(raw_obs.get("imu_acc"), dtype=np.float32)
            imu_gyro = np.asarray(raw_obs.get("imu_gyro"), dtype=np.float32)
            camera_rgb = np.asarray(raw_obs.get("camera_rgb"), dtype=np.uint8)
        except (KeyError, TypeError, ValueError) as exc:
            raise AdapterError("G1 observation missing or invalid key: %s" % exc) from exc

        _validate_vec(joint_pos, 29, "joint_pos")
        _validate_vec(joint_vel, 29, "joint_vel")
        _validate_vec(joint_torque, 29, "joint_torque")
        _validate_vec(imu_quat, 4, "imu_quat")
        _validate_vec(imu_acc, 3, "imu_acc")
        _validate_vec(imu_gyro, 3, "imu_gyro")

        # Validate RGB image shape HWC
        if camera_rgb.ndim != 3 or camera_rgb.shape[-1] != 3:
            raise AdapterError(
                "G1 camera_rgb must be HWC, got %s" % (camera_rgb.shape,)
            )

        return {
            "observation_id": raw_obs.get("observation_id", "g1_obs_0"),
            "sensors": {
                "joint_pos": {
                    "kind": "vector",
                    "observation_key": "joint_pos",
                    "data": np.ascontiguousarray(joint_pos.astype(np.float32)),
                    "dtype": "float32",
                },
                "joint_vel": {
                    "kind": "vector",
                    "observation_key": "joint_vel",
                    "data": np.ascontiguousarray(joint_vel.astype(np.float32)),
                    "dtype": "float32",
                },
                "joint_torque": {
                    "kind": "vector",
                    "observation_key": "joint_torque",
                    "data": np.ascontiguousarray(joint_torque.astype(np.float32)),
                    "dtype": "float32",
                },
                "imu_quat": {
                    "kind": "vector",
                    "observation_key": "imu_quat",
                    "data": np.ascontiguousarray(imu_quat.astype(np.float32)),
                    "dtype": "float32",
                },
                "imu_acc": {
                    "kind": "vector",
                    "observation_key": "imu_acc",
                    "data": np.ascontiguousarray(imu_acc.astype(np.float32)),
                    "dtype": "float32",
                },
                "imu_gyro": {
                    "kind": "vector",
                    "observation_key": "imu_gyro",
                    "data": np.ascontiguousarray(imu_gyro.astype(np.float32)),
                    "dtype": "float32",
                },
                "camera_rgb": {
                    "kind": "image",
                    "observation_key": "camera_rgb",
                    "data": np.ascontiguousarray(camera_rgb.astype(np.uint8)),
                    "dtype": "uint8",
                    "layout": "HWC",
                },
            },
            "target_info": target_info,
            "g1": {
                "robot": raw_obs.get("robot", "g1_29dof"),
                "dof": 29,
                "step_index": target_info.get("target_step_index", 0),
                "control_mode": target_info.get("control_mode", "position"),
            },
        }

    def to_executable_action_chunk(
        self,
        action_chunk: dict[str, Any],
        target_info: dict[str, Any],
    ) -> dict[str, Any]:
        actions = np.asarray(action_chunk.get("actions"), dtype=np.float32)
        if actions.ndim != 2:
            raise AdapterError("G1 actions must have shape [T,A], got %s" % (actions.shape,))
        if actions.shape[1] != 29:
            raise AdapterError("G1 action shape mismatch: expected [T,29], got %s" % (actions.shape,))
        if not np.isfinite(actions).all():
            raise AdapterError("G1 actions contain NaN or Inf")

        max_chunk = target_info.get("max_chunk_size")
        if max_chunk is not None and actions.shape[0] > int(max_chunk):
            raise AdapterError("G1 action chunk too large: %d > %d" % (actions.shape[0], max_chunk))

        contract = dict(action_chunk.get("action_contract", {}))
        contract.setdefault(
            "id", target_info.get("action_contract_id", "g1_29dof_joint_position_v1")
        )
        contract.setdefault("shape", [int(actions.shape[0]), 29])
        contract.setdefault("dtype", "float32")
        contract.setdefault("normalized", False)

        return {
            "chunk_id": action_chunk.get("chunk_id", "g1_chunk"),
            "source_observation_id": action_chunk.get("source_observation_id"),
            "source_policy_seq": action_chunk.get("source_policy_seq"),
            "action_contract": contract,
            "provenance": action_chunk.get("provenance", {}),
            "actions": np.ascontiguousarray(actions, dtype=np.float32),
            "safety": {
                "require_target_side_validation": True,
                "stop_on_timeout": True,
                "stop_on_nan": True,
            },
        }


def _validate_vec(arr: np.ndarray, size: int, name: str) -> None:
    if arr.shape != (size,):
        raise AdapterError("%s must have shape [%d], got %s" % (name, size, arr.shape))
