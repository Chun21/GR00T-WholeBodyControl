"""Reusable human-pose conversion utilities shared by teleop input pipelines."""

import numpy as np
from scipy.spatial.transform import Rotation as R, Rotation as sRot
import torch

from gear_sonic.trl.utils.rotation_conversion import decompose_rotation_aa
from gear_sonic.trl.utils.torch_transform import (
    angle_axis_to_quaternion,
    compute_human_joints,
    quat_apply,
    quat_inv,
    quaternion_to_angle_axis,
    quaternion_to_rotation_matrix,
)

try:
    from gear_sonic.isaac_utils.rotations import remove_smpl_base_rot, smpl_root_ytoz_up
except ImportError:
    remove_smpl_base_rot = None
    smpl_root_ytoz_up = None


def process_smpl_joints(body_pose, global_orient, transl):
    """Process SMPL parameters and compute local joints and orientation features."""
    global_orient_quat = angle_axis_to_quaternion(global_orient)
    if smpl_root_ytoz_up is not None:
        global_orient_quat = smpl_root_ytoz_up(global_orient_quat)
    global_orient_new = quaternion_to_angle_axis(global_orient_quat)

    joints = compute_human_joints(
        body_pose=body_pose[..., :63],
        global_orient=global_orient_new,
    )

    if remove_smpl_base_rot is not None:
        global_orient_quat = remove_smpl_base_rot(global_orient_quat, w_last=False)

    global_orient_quat_inv = quat_inv(global_orient_quat).unsqueeze(1).repeat(1, joints.shape[1], 1)
    smpl_joints_local = quat_apply(global_orient_quat_inv, joints)
    global_orient_mat = quaternion_to_rotation_matrix(global_orient_quat)
    global_orient_6d = global_orient_mat[..., :2].reshape(1, 6)

    return {
        "smpl_pose": body_pose,
        "joints": joints,
        "smpl_joints_local": smpl_joints_local,
        "global_orient_quat": global_orient_quat,
        "global_orient_6d": global_orient_6d,
        "adjusted_transl": transl,
    }


def compute_from_body_poses(parent_indices: list, device, body_poses_np: np.ndarray):
    """Compute SMPL-related features from body poses in [x, y, z, qx, qy, qz, qw] format."""
    positions = body_poses_np[:, :3]
    global_quats = body_poses_np[:, [6, 3, 4, 5]]

    global_rots = sRot.from_quat(global_quats, scalar_first=True)
    global_rots = global_rots * sRot.from_euler("y", 180, degrees=True)

    local_rots = []
    for i in range(24):
        if parent_indices[i] == -1:
            local_rots.append(global_rots[i])
        else:
            local_rots.append(global_rots[parent_indices[i]].inv() * global_rots[i])

    pose_aa = np.array([rot.as_rotvec() for rot in local_rots])
    body_pose = torch.from_numpy(pose_aa[1:].flatten()).float().to(device).unsqueeze(0)
    global_orient = torch.from_numpy(pose_aa[0]).float().to(device).unsqueeze(0)
    transl = torch.from_numpy(positions[0]).float().to(device).unsqueeze(0)
    return process_smpl_joints(body_pose, global_orient, transl)


def _ensure_pose_batch(smpl_pose: np.ndarray) -> np.ndarray:
    """Normalize pose shape to [N, 21, 3] for downstream wrist extraction."""
    arr = np.asarray(smpl_pose)
    if arr.ndim == 2:
        if arr.shape != (21, 3):
            raise ValueError(f"Expected pose shape (21,3), got {arr.shape}")
        return arr.reshape(1, 21, 3)
    if arr.ndim == 3 and arr.shape[1:] == (21, 3):
        return arr
    raise ValueError(f"Expected pose shape (21,3) or (N,21,3), got {arr.shape}")


def _normalize_wxyz_quaternion_batch(quats_wxyz: np.ndarray) -> np.ndarray:
    """Normalize wxyz quaternions; replace zero-norm rows with identity."""
    quats = np.asarray(quats_wxyz, dtype=np.float64).copy()
    norms = np.linalg.norm(quats, axis=1)
    invalid_mask = (~np.isfinite(quats).all(axis=1)) | (~np.isfinite(norms)) | (norms < 1e-8)
    if np.any(invalid_mask):
        quats[invalid_mask] = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        norms = np.linalg.norm(quats, axis=1)
    quats /= norms[:, None]
    return quats


def _safe_swing_quaternion_from_axis_angle(rotation_aa: np.ndarray, axis: np.ndarray) -> np.ndarray:
    """Compute swing quaternion safely; zero-angle rows are treated as identity."""
    rot = np.asarray(rotation_aa, dtype=np.float64)
    if rot.ndim != 2 or rot.shape[1] != 3:
        raise ValueError(f"Expected rotation_aa shape (N, 3), got {rot.shape}")

    swing = np.tile(np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64), (rot.shape[0], 1))
    non_zero_mask = np.linalg.norm(rot, axis=1) > 1e-8
    if np.any(non_zero_mask):
        _, q_swing = decompose_rotation_aa(rot[non_zero_mask], axis)
        swing[non_zero_mask] = _normalize_wxyz_quaternion_batch(q_swing)
    return swing


def extract_g1_wrist_joint_pos(smpl_pose: np.ndarray) -> np.ndarray:
    """Convert SMPL arm/wrist rotations into G1 wrist joint targets (29-dim vector)."""
    body_pose = _ensure_pose_batch(smpl_pose)
    joint_pos = np.zeros(29)

    smpl_l_elbow_aa = body_pose[:, 17]
    smpl_l_wrist_aa = body_pose[:, 19]
    smpl_r_elbow_aa = body_pose[:, 18]
    smpl_r_wrist_aa = body_pose[:, 20]

    g1_l_elbow_axis = np.array([0, 1, 0], dtype=np.float64)
    g1_l_elbow_q_swing = _safe_swing_quaternion_from_axis_angle(smpl_l_elbow_aa, g1_l_elbow_axis)
    g1_r_elbow_axis = np.array([0, 1, 0], dtype=np.float64)
    g1_r_elbow_q_swing = _safe_swing_quaternion_from_axis_angle(smpl_r_elbow_aa, g1_r_elbow_axis)

    l_elbow_swing_euler = R.from_quat(g1_l_elbow_q_swing[:, [1, 2, 3, 0]]).as_euler(
        "XYZ", degrees=False
    )
    r_elbow_swing_euler = R.from_quat(g1_r_elbow_q_swing[:, [1, 2, 3, 0]]).as_euler(
        "XYZ", degrees=False
    )
    l_wrist_euler = R.from_rotvec(smpl_l_wrist_aa).as_euler("XYZ", degrees=False)
    r_wrist_euler = R.from_rotvec(smpl_r_wrist_aa).as_euler("XYZ", degrees=False)

    g1_l_wrist_roll = l_elbow_swing_euler[:, 0] + l_wrist_euler[:, 0]
    g1_l_wrist_pitch = -l_wrist_euler[:, 1]
    g1_l_wrist_yaw = l_elbow_swing_euler[:, 2] + l_wrist_euler[:, 2]
    g1_r_wrist_roll = -(r_elbow_swing_euler[:, 0] + r_wrist_euler[:, 0])
    g1_r_wrist_pitch = -r_wrist_euler[:, 1]
    g1_r_wrist_yaw = r_elbow_swing_euler[:, 2] + r_wrist_euler[:, 2]

    joint_pos[23] = g1_l_wrist_roll[0]
    joint_pos[25] = -g1_l_wrist_pitch[0]
    joint_pos[27] = g1_l_wrist_yaw[0]
    joint_pos[24] = g1_r_wrist_roll[0]
    joint_pos[26] = g1_r_wrist_pitch[0]
    joint_pos[28] = g1_r_wrist_yaw[0]
    return joint_pos
