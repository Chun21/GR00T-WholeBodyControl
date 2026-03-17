"""Adapt Nokov skeleton frames to the 24x7 body pose format used by teleop."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R


def _normalize_quat_xyzw(quat: np.ndarray) -> np.ndarray:
    """Normalize xyzw quaternion and fallback to identity for invalid values."""
    q = np.asarray(quat, dtype=np.float32).reshape(4)
    if not np.isfinite(q).all():
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32)
    norm = float(np.linalg.norm(q))
    if norm < 1e-8:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32)
    return q / norm


def _quat_mul_xyzw(lhs: np.ndarray, rhs: np.ndarray) -> np.ndarray:
    """Hamilton product for xyzw quaternions."""
    x1, y1, z1, w1 = lhs
    x2, y2, z2, w2 = rhs
    return np.array(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ],
        dtype=np.float32,
    )


@dataclass(frozen=True)
class SkeletonAdapter:
    skeleton_name: str | None
    skeleton_id: int | None
    root_segment: str
    unit_scale: float
    segment_ids: dict[str, int]
    joint_map: dict[int, str]
    required_segments: tuple[str, ...]
    joint_quat_offset: dict[str, np.ndarray]
    world_rotation: np.ndarray
    world_translation: np.ndarray
    world_quat_xyzw: np.ndarray

    @classmethod
    def from_dict(cls, config: dict[str, Any]) -> "SkeletonAdapter":
        segment_ids = {str(k): int(v) for k, v in dict(config.get("segment_ids", {})).items()}
        joint_map_raw = dict(config.get("joint_map", {}))
        joint_map = {int(k): str(v) for k, v in joint_map_raw.items()}

        quat_offset: dict[str, np.ndarray] = {}
        for key, value in dict(config.get("joint_quat_offset", {})).items():
            arr = np.asarray(value, dtype=np.float32)
            if arr.size != 4:
                raise ValueError(f"joint_quat_offset for {key} must have 4 elements")
            quat_offset[str(key)] = _normalize_quat_xyzw(arr)

        world_transform = dict(config.get("world_transform", {}))
        world_rotation = np.asarray(
            world_transform.get("rotation", np.eye(3, dtype=np.float32)), dtype=np.float32
        )
        world_translation = np.asarray(
            world_transform.get("translation", np.zeros(3, dtype=np.float32)), dtype=np.float32
        )
        if world_rotation.shape != (3, 3):
            raise ValueError("world_transform.rotation must be 3x3")
        if world_translation.shape != (3,):
            raise ValueError("world_transform.translation must be length 3")
        world_quat_xyzw = R.from_matrix(world_rotation).as_quat().astype(np.float32)

        return cls(
            skeleton_name=config.get("skeleton_name"),
            skeleton_id=config.get("skeleton_id"),
            root_segment=str(config["root_segment"]),
            unit_scale=float(config.get("unit_scale", 1.0)),
            segment_ids=segment_ids,
            joint_map=joint_map,
            required_segments=tuple(str(x) for x in config.get("required_segments", [])),
            joint_quat_offset=quat_offset,
            world_rotation=world_rotation,
            world_translation=world_translation,
            world_quat_xyzw=_normalize_quat_xyzw(world_quat_xyzw),
        )

    def _pick_skeleton(self, frame: Any) -> Any:
        skeletons = list(getattr(frame, "skeletons", []))
        if not skeletons:
            raise ValueError("No skeletons in frame")

        if self.skeleton_id is not None:
            for skeleton in skeletons:
                if int(getattr(skeleton, "skeleton_id")) == int(self.skeleton_id):
                    self._validate_skeleton_name(skeleton)
                    return skeleton
            raise ValueError(f"skeleton id {self.skeleton_id} not found")

        # Fallback: first skeleton + optional name check.
        skeleton = skeletons[0]
        self._validate_skeleton_name(skeleton)
        return skeleton

    def _validate_skeleton_name(self, skeleton: Any) -> None:
        if self.skeleton_name is None:
            return
        actual_name = getattr(skeleton, "name", None)
        if actual_name is None:
            return
        if str(actual_name) != str(self.skeleton_name):
            raise ValueError(
                f"skeleton name mismatch: expected {self.skeleton_name}, got {actual_name}"
            )

    def adapt(self, frame: Any) -> np.ndarray:
        body_poses = np.zeros((24, 7), dtype=np.float32)
        body_poses[:, 6] = 1.0  # default identity quaternion [0,0,0,1]

        skeleton = self._pick_skeleton(frame)
        segment_poses = list(getattr(skeleton, "segment_poses", []))
        id_to_pose = {int(seg.segment_id): seg for seg in segment_poses}

        for seg_name in self.required_segments:
            seg_id = self.segment_ids.get(seg_name)
            if seg_id is None or seg_id not in id_to_pose:
                raise ValueError(f"required segment missing: {seg_name}")

        for joint_idx, seg_name in self.joint_map.items():
            seg_id = self.segment_ids.get(seg_name)
            if seg_id is None or seg_id not in id_to_pose:
                raise ValueError(f"mapped segment missing: {seg_name}")
            if joint_idx < 0 or joint_idx >= 24:
                raise ValueError(f"joint index out of range: {joint_idx}")

        root_id = self.segment_ids.get(self.root_segment)
        if root_id is None or root_id not in id_to_pose:
            raise ValueError(f"required segment missing: {self.root_segment}")
        root_pose = id_to_pose[root_id]
        root_pos = (
            self.world_rotation @ (np.asarray(root_pose.position, dtype=np.float32) * self.unit_scale)
        ) + self.world_translation

        for joint_idx, seg_name in self.joint_map.items():
            seg_pose = id_to_pose[self.segment_ids[seg_name]]

            raw_pos = np.asarray(seg_pose.position, dtype=np.float32) * self.unit_scale
            pos = (self.world_rotation @ raw_pos) + self.world_translation - root_pos
            quat = _normalize_quat_xyzw(np.asarray(seg_pose.orientation, dtype=np.float32))
            quat = _normalize_quat_xyzw(_quat_mul_xyzw(self.world_quat_xyzw, quat))

            offset = self.joint_quat_offset.get(seg_name)
            if offset is not None:
                quat = _normalize_quat_xyzw(_quat_mul_xyzw(quat, offset))

            body_poses[joint_idx, :3] = pos.astype(np.float32)
            body_poses[joint_idx, 3:7] = quat.astype(np.float32)

        return body_poses
