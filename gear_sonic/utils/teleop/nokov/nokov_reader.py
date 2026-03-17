"""Reader wrapper for Nokov Python SDK frames and model descriptions."""

from __future__ import annotations

import ctypes
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Any


@dataclass(frozen=True)
class SegmentDescription:
    segment_id: int
    name: str
    parent_id: int


@dataclass(frozen=True)
class SkeletonDescription:
    skeleton_id: int
    name: str
    segments: list[SegmentDescription]


@dataclass(frozen=True)
class SegmentPose:
    segment_id: int
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    name: str | None = None


@dataclass(frozen=True)
class SkeletonFrame:
    skeleton_id: int
    segment_poses: list[SegmentPose]
    name: str | None = None


@dataclass(frozen=True)
class MocapFrame:
    frame_index: int
    timestamp: int
    skeletons: list[SkeletonFrame]


def _decode_name(raw_name: Any) -> str:
    if isinstance(raw_name, bytes):
        return raw_name.decode("utf-8", errors="ignore").rstrip("\x00")
    if isinstance(raw_name, str):
        return raw_name.rstrip("\x00")
    return str(raw_name)


class NokovReader:
    """Thin adapter around `nokov.nokovsdk.PySDKClient`."""

    def __init__(self, server_ip: str, sdk_module: Any = None):
        self.server_ip = server_ip
        if sdk_module is None:
            from nokov.nokovsdk import DataDescriptions, DataDescriptors, PySDKClient

            sdk_module = SimpleNamespace(
                DataDescriptions=DataDescriptions,
                DataDescriptors=DataDescriptors,
                PySDKClient=PySDKClient,
            )
        self._sdk = sdk_module
        self._client = self._sdk.PySDKClient()
        self._skeleton_name_by_id: dict[int, str] | None = None
        self._segment_name_by_skeleton_id: dict[int, dict[int, str]] | None = None
        ret = self._client.Initialize(server_ip.encode("utf8"))
        if ret != 0:
            raise RuntimeError(f"Failed to initialize Nokov SDK for {server_ip}, ret={ret}")

    def _descriptor_skeleton_value(self) -> int:
        return int(self._sdk.DataDescriptors.Descriptor_Skeleton.value)

    def _resolve_data_descriptions(self):
        """
        Resolve data descriptions across two SDK call styles:
        1) direct-pointer style: returns pointer with `.contents`
        2) out-parameter style: returns ret code and writes pointer to arg
        """
        getter = self._client.PyGetDataDescriptions

        # Try ctypes pointer out-param style when DataDescriptions type is available.
        if hasattr(self._sdk, "DataDescriptions"):
            try:
                out_ptr = ctypes.POINTER(self._sdk.DataDescriptions)()
                ret = getter(out_ptr)
                if isinstance(ret, int):
                    if ret != 0:
                        raise RuntimeError(
                            f"Failed to get data descriptions for {self.server_ip}, ret={ret}"
                        )
                    if bool(out_ptr):
                        return out_ptr.contents
                elif ret is not None and hasattr(ret, "contents"):
                    return ret.contents
            except TypeError:
                # Some fake SDKs don't accept ctypes out_ptr. Fall through to generic handling.
                pass

        # Generic holder-style out-param for tests/mocks that don't expose ctypes types.
        holder = SimpleNamespace(pointer=None, value=None, out=None, contents=None)
        try:
            ret = getter(holder)
            if isinstance(ret, int):
                if ret != 0:
                    raise RuntimeError(
                        f"Failed to get data descriptions for {self.server_ip}, ret={ret}"
                    )
                candidate = (
                    holder.pointer
                    or holder.value
                    or holder.out
                    or holder.contents
                )
                if candidate is not None:
                    return candidate.contents if hasattr(candidate, "contents") else candidate
            elif ret is not None and hasattr(ret, "contents"):
                return ret.contents
        except TypeError:
            pass

        # Legacy direct-pointer style used by existing fake SDK fixture.
        ret = getter(None)
        if isinstance(ret, int):
            if ret != 0:
                raise RuntimeError(
                    f"Failed to get data descriptions for {self.server_ip}, ret={ret}"
                )
            return None
        if ret and hasattr(ret, "contents"):
            return ret.contents
        return None

    def list_skeletons(self) -> list[SkeletonDescription]:
        data_descs = self._resolve_data_descriptions()
        if data_descs is None:
            return []
        skeleton_type = self._descriptor_skeleton_value()
        skeletons: list[SkeletonDescription] = []
        name_by_id: dict[int, str] = {}
        segment_name_by_skeleton_id: dict[int, dict[int, str]] = {}
        for i in range(int(data_descs.nDataDescriptions)):
            data_desc = data_descs.arrDataDescriptions[i]
            if int(data_desc.type) != skeleton_type:
                continue
            skeleton_ptr = data_desc.Data.SkeletonDescription
            if not skeleton_ptr:
                continue
            skeleton = skeleton_ptr.contents
            segments: list[SegmentDescription] = []
            for j in range(int(skeleton.nRigidBodies)):
                rb = skeleton.RigidBodies[j]
                segments.append(
                    SegmentDescription(
                        segment_id=int(rb.ID),
                        name=_decode_name(rb.szName),
                        parent_id=int(rb.parentID),
                    )
                )
            skeleton_id = int(skeleton.skeletonID)
            skeleton_name = _decode_name(skeleton.szName)
            name_by_id[skeleton_id] = skeleton_name
            segment_name_by_skeleton_id[skeleton_id] = {seg.segment_id: seg.name for seg in segments}
            skeletons.append(
                SkeletonDescription(
                    skeleton_id=skeleton_id,
                    name=skeleton_name,
                    segments=segments,
                )
            )
        self._skeleton_name_by_id = name_by_id
        self._segment_name_by_skeleton_id = segment_name_by_skeleton_id
        return skeletons

    def get_latest_frame(self) -> MocapFrame | None:
        frame_ptr = self._client.PyGetLastFrameOfMocapData()
        if not frame_ptr:
            return None
        try:
            frame = frame_ptr.contents
            if self._skeleton_name_by_id is None or self._segment_name_by_skeleton_id is None:
                self.list_skeletons()
            name_by_id = self._skeleton_name_by_id or {}
            segment_name_by_skeleton_id = self._segment_name_by_skeleton_id or {}
            skeleton_frames: list[SkeletonFrame] = []
            for i in range(int(frame.nSkeletons)):
                skeleton = frame.Skeletons[i]
                skeleton_id = int(skeleton.skeletonID)
                segment_poses: list[SegmentPose] = []
                for j in range(int(skeleton.nRigidBodies)):
                    segment = skeleton.RigidBodyData[j]
                    segment_id = int(segment.ID)
                    segment_poses.append(
                        SegmentPose(
                            segment_id=segment_id,
                            position=(float(segment.x), float(segment.y), float(segment.z)),
                            orientation=(
                                float(segment.qx),
                                float(segment.qy),
                                float(segment.qz),
                                float(segment.qw),
                            ),
                            name=segment_name_by_skeleton_id.get(skeleton_id, {}).get(segment_id),
                        )
                    )
                skeleton_frames.append(
                    SkeletonFrame(
                        skeleton_id=skeleton_id,
                        name=name_by_id.get(skeleton_id),
                        segment_poses=segment_poses,
                    )
                )
            return MocapFrame(
                frame_index=int(frame.iFrame),
                timestamp=int(frame.iTimeStamp),
                skeletons=skeleton_frames,
            )
        finally:
            self._client.PyNokovFreeFrame(frame_ptr)
