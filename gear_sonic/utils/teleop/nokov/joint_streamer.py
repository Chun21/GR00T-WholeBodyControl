from __future__ import annotations

import numpy as np

from gear_sonic.utils.teleop.nokov.gmr_retarget import RetargetedQposFrame
from gear_sonic.utils.teleop.zmq.zmq_planner_sender import pack_pose_message

MUJOCO_TO_ISAACLAB_DOF = np.array(
    [
        0,
        6,
        12,
        1,
        7,
        13,
        2,
        8,
        14,
        3,
        9,
        15,
        22,
        4,
        10,
        16,
        23,
        5,
        11,
        17,
        24,
        18,
        25,
        19,
        26,
        20,
        27,
        21,
        28,
    ],
    dtype=np.int64,
)


class NokovJointStreamer:
    def __init__(self, topic: str = 'pose') -> None:
        self.topic = topic

    def build_message(self, frame: RetargetedQposFrame) -> bytes:
        joint_pos_mujoco = np.asarray(frame.qpos, dtype=np.float32).reshape(-1)
        if joint_pos_mujoco.shape != (29,):
            raise ValueError(f"Expected 29 joint positions, got {joint_pos_mujoco.shape}")
        joint_pos_isaaclab = joint_pos_mujoco[MUJOCO_TO_ISAACLAB_DOF]
        pose_data = {
            'body_quat_w': np.asarray(frame.root_quat, dtype=np.float32).reshape(1, 4),
            'frame_index': np.array([int(frame.frame_index)], dtype=np.int64),
            'joint_pos': joint_pos_isaaclab.reshape(1, 29),
            'joint_vel': np.zeros((1, 29), dtype=np.float32),
        }
        return pack_pose_message(pose_data, topic=self.topic, version=1)
