from __future__ import annotations

import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

from gear_sonic.utils.teleop.nokov.nokov_reader import MocapFrame


def _load_transform(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(path)
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict):
        raise ValueError('transform config must be a mapping')
    rot = np.asarray(data.get('rotation'), dtype=np.float64)
    trans = np.asarray(data.get('translation'), dtype=np.float64)
    if rot.shape != (3, 3):
        raise ValueError('rotation must be 3x3')
    if trans.shape != (3,):
        raise ValueError('translation must be length 3')
    return rot, trans


def _normalize_names_xrobot(frame_map: dict[str, tuple[np.ndarray, np.ndarray]]) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    alias = {
        'Pelvis': ['Pelvis', 'pelvis', 'Hips', 'Hip', 'Root', 'ROOT', 'root'],
        'Spine3': ['Spine3', 'Spine2', 'Spine1', 'Spine', 'Chest', 'UpperChest'],
        'Left_Hip': ['Left_Hip', 'LeftUpLeg', 'LHip', 'LeftUpperLeg', 'LeftThigh'],
        'Left_Knee': ['Left_Knee', 'LeftLeg', 'LeftLowerLeg', 'LeftShin'],
        'Left_Foot': ['Left_Foot', 'LeftFoot', 'LeftAnkle', 'LeftFootEnd'],
        'Left_Shoulder': ['Left_Shoulder', 'LeftShoulder', 'LeftArm', 'LeftUpperArm'],
        'Left_Elbow': ['Left_Elbow', 'LeftForeArm', 'LeftLowerArm', 'LeftArmLower'],
        'Left_Wrist': ['Left_Wrist', 'LeftHand', 'LeftHandEnd', 'LeftWrist'],
        'Right_Hip': ['Right_Hip', 'RightUpLeg', 'RHip', 'RightUpperLeg', 'RightThigh'],
        'Right_Knee': ['Right_Knee', 'RightLeg', 'RightLowerLeg', 'RightShin'],
        'Right_Foot': ['Right_Foot', 'RightFoot', 'RightAnkle', 'RightFootEnd'],
        'Right_Shoulder': ['Right_Shoulder', 'RightShoulder', 'RightArm', 'RightUpperArm'],
        'Right_Elbow': ['Right_Elbow', 'RightForeArm', 'RightLowerArm', 'RightArmLower'],
        'Right_Wrist': ['Right_Wrist', 'RightHand', 'RightHandEnd', 'RightWrist'],
    }
    normalized = dict(frame_map)
    for target_name, candidates in alias.items():
        if target_name in normalized:
            continue
        for candidate in candidates:
            if candidate in frame_map:
                normalized[target_name] = frame_map[candidate]
                break
    return normalized


def _normalize_names_bvh_nokov(frame_map: dict[str, tuple[np.ndarray, np.ndarray]]) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    normalized = dict(frame_map)
    if 'LeftFootMod' not in normalized and 'LeftFoot' in normalized:
        normalized['LeftFootMod'] = normalized['LeftFoot']
    if 'RightFootMod' not in normalized and 'RightFoot' in normalized:
        normalized['RightFootMod'] = normalized['RightFoot']
    if 'Spine2' not in normalized:
        if 'Spine3' in normalized:
            normalized['Spine2'] = normalized['Spine3']
        elif 'Spine1' in normalized:
            normalized['Spine2'] = normalized['Spine1']
    return normalized


@dataclass(frozen=True)
class RetargetedQposFrame:
    frame_index: int
    timestamp: int
    root_pos: np.ndarray
    root_quat: np.ndarray
    qpos: np.ndarray


class NokovGMRRetargeter:
    def __init__(
        self,
        transform_config: str | Path,
        src_human: str = 'xrobot',
        tgt_robot: str = 'unitree_g1',
        human_height: float = 1.8,
        offset_to_ground: bool = False,
        gmr_factory: Callable[..., Any] | None = None,
    ) -> None:
        rot_mat, trans = _load_transform(transform_config)
        self._rot_align = R.from_matrix(rot_mat)
        self._trans = trans.astype(np.float64)
        self._src_human = src_human
        self._offset_to_ground = offset_to_ground
        if gmr_factory is None:
            gmr_root = os.environ.get('GMR_ROOT', '/home/chunyu/programs/GMR')
            if gmr_root not in sys.path:
                sys.path.insert(0, gmr_root)
            from general_motion_retargeting.motion_retarget import GeneralMotionRetargeting
            gmr_factory = GeneralMotionRetargeting
        self._gmr = gmr_factory(
            src_human=src_human,
            tgt_robot=tgt_robot,
            actual_human_height=human_height,
            use_velocity_limit=False,
            verbose=False,
        )

    def _normalize_names(self, frame_map: dict[str, tuple[np.ndarray, np.ndarray]]) -> dict[str, tuple[np.ndarray, np.ndarray]]:
        if self._src_human == 'bvh_nokov':
            return _normalize_names_bvh_nokov(frame_map)
        if self._src_human == 'xrobot':
            return _normalize_names_xrobot(frame_map)
        return frame_map

    def _convert_frame(self, frame: MocapFrame) -> dict[str, tuple[np.ndarray, np.ndarray]]:
        if not frame.skeletons:
            raise ValueError('No skeletons in frame')
        skeleton = frame.skeletons[0]
        frame_map: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        for segment in skeleton.segment_poses:
            if not segment.name:
                continue
            pos_m = np.asarray(segment.position, dtype=np.float64) / 1000.0
            quat_xyzw = np.asarray(segment.orientation, dtype=np.float64)
            quat_wxyz = np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]], dtype=np.float64)
            pos_out = self._rot_align.apply(pos_m) + self._trans
            rot_body = R.from_quat(quat_wxyz, scalar_first=True)
            rot_out = self._rot_align * rot_body
            quat_out = rot_out.as_quat(scalar_first=True)
            frame_map[segment.name] = (pos_out, quat_out)
        frame_map = self._normalize_names(frame_map)
        if self._src_human == 'xrobot' and 'Pelvis' not in frame_map:
            raise ValueError('Pelvis missing after name normalization')
        return frame_map

    def retarget_frame(self, frame: MocapFrame) -> RetargetedQposFrame:
        human_data = self._convert_frame(frame)
        qpos_all = np.asarray(self._gmr.retarget(human_data, offset_to_ground=self._offset_to_ground), dtype=np.float32)
        if qpos_all.shape[0] < 36:
            raise ValueError(f'invalid qpos length: {qpos_all.shape[0]}')
        root_pos = qpos_all[:3].astype(np.float32)
        root_quat = qpos_all[3:7].astype(np.float32)
        qpos = qpos_all[7:36].astype(np.float32)
        norm = float(np.linalg.norm(root_quat))
        if norm < 1e-6:
            raise ValueError('invalid root quaternion norm')
        root_quat = root_quat / norm
        return RetargetedQposFrame(
            frame_index=int(frame.frame_index),
            timestamp=int(frame.timestamp),
            root_pos=root_pos,
            root_quat=root_quat,
            qpos=qpos,
        )
