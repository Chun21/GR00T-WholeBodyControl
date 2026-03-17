"""Build ZMQ pose messages from adapted Nokov body poses."""

from __future__ import annotations

import numpy as np
import torch

from gear_sonic.utils.teleop.human_pose_pipeline import (
    compute_from_body_poses,
    extract_g1_wrist_joint_pos,
)
from gear_sonic.utils.teleop.zmq.zmq_planner_sender import pack_pose_message


class NokovPoseStreamer:
    """Minimal pose-message builder for Nokov teleoperation."""

    _PARENT_INDICES = [
        -1,
        0,
        0,
        0,
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        9,
        9,
        9,
        12,
        13,
        14,
        16,
        17,
        18,
        19,
        20,
        22,
    ]

    def __init__(self, topic: str = "pose", device=None):
        self.topic = topic
        if device is None:
            device = torch.device("cpu")
        self.device = device

    def build_message(self, body_poses_np, frame_index: int) -> bytes:
        body_poses = np.asarray(body_poses_np, dtype=np.float32)
        if body_poses.shape != (24, 7):
            raise ValueError(f"Expected body_poses_np shape (24,7), got {body_poses.shape}")

        latest = compute_from_body_poses(
            parent_indices=self._PARENT_INDICES,
            device=self.device,
            body_poses_np=body_poses,
        )

        smpl_pose = (
            latest["smpl_pose"].detach().cpu().numpy()[:, :63].reshape(-1, 21, 3).astype(np.float32)
        )
        smpl_joints = latest["smpl_joints_local"].detach().cpu().numpy().astype(np.float32)
        body_quat_w = latest["global_orient_quat"].detach().cpu().numpy().astype(np.float32)

        wrist_joint_pos = extract_g1_wrist_joint_pos(smpl_pose[0]).astype(np.float32)
        joint_pos = np.expand_dims(wrist_joint_pos, axis=0)

        pose_data = {
            "smpl_pose": smpl_pose,
            "smpl_joints": smpl_joints,
            "body_quat_w": body_quat_w,
            "joint_pos": joint_pos,
            "joint_vel": np.zeros((1, 29), dtype=np.float32),
            "frame_index": np.array([int(frame_index)], dtype=np.int64),
            "left_hand_joints": np.zeros((7,), dtype=np.float32),
            "right_hand_joints": np.zeros((7,), dtype=np.float32),
        }
        return pack_pose_message(pose_data, topic=self.topic, version=3)
