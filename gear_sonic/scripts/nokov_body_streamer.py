"""Nokov body-stream bridge CLI."""

from __future__ import annotations

import argparse
from pathlib import Path
import time

import yaml
import zmq

from gear_sonic.utils.teleop.nokov.nokov_reader import NokovReader
from gear_sonic.utils.teleop.nokov.gmr_retarget import NokovGMRRetargeter
from gear_sonic.utils.teleop.nokov.joint_streamer import NokovJointStreamer

DEFAULT_CONFIG_PATH = "config/teleop/nokov_g1_mapping.yaml"
DEFAULT_TEMPLATE_PATH = "config/teleop/nokov_g1_mapping.example.yaml"
DEFAULT_TRANSFORM_CONFIG_PATH = "config/teleop/xing_to_sim.yaml"


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Bridge Nokov mocap to ZMQ pose stream")
    parser.add_argument("--server-ip", required=True, help="Nokov server IP")
    parser.add_argument("--config", default=DEFAULT_CONFIG_PATH, help="Mapping config YAML path")
    parser.add_argument("--list-skeletons", action="store_true", help="List skeletons and exit")
    parser.add_argument(
        "--write-template-config",
        action="store_true",
        help="Write template mapping config and exit",
    )
    parser.add_argument("--zmq-port", type=int, default=5556, help="ZMQ PUB port")
    parser.add_argument(
        "--calibrate-seconds",
        type=float,
        default=0.0,
        help="Optional warm-up seconds before entering stream loop (default: 0)",
    )
    parser.add_argument("--transform-config", default=DEFAULT_TRANSFORM_CONFIG_PATH, help="Xing/Nokov to sim transform YAML")
    parser.add_argument("--src-human", default="xrobot", help="GMR source human preset")
    parser.add_argument("--tgt-robot", default="unitree_g1", help="GMR target robot preset")
    parser.add_argument("--human-height", type=float, default=1.8, help="Actual human height for GMR scaling")
    parser.add_argument("--offset-to-ground", action="store_true", help="Enable GMR ground offset")
    return parser


def load_config(config_path: str | Path) -> dict:
    config_path = Path(config_path)
    if not config_path.exists():
        raise FileNotFoundError(f"Config file not found: {config_path}")
    data = yaml.safe_load(config_path.read_text())
    if not isinstance(data, dict):
        raise ValueError(f"Invalid config format in {config_path}")
    return data


def write_template_config(
    output_path: str | Path, template_path: str | Path = DEFAULT_TEMPLATE_PATH
) -> Path:
    output = Path(output_path)
    template = Path(template_path)
    if not template.exists():
        raise FileNotFoundError(f"Template config not found: {template}")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(template.read_text())
    return output


def print_skeletons(reader: NokovReader) -> int:
    skeletons = reader.list_skeletons()
    if not skeletons:
        print("No skeletons found.")
        return 0
    for sk in skeletons:
        print(f"Skeleton id={sk.skeleton_id}, name={sk.name}, segments={len(sk.segments)}")
        for seg in sk.segments:
            print(f"  - id={seg.segment_id}, parent={seg.parent_id}, name={seg.name}")
    return 0


def run_stream_loop(
    reader: NokovReader,
    retargeter: NokovGMRRetargeter,
    streamer: NokovJointStreamer,
    socket,
    poll_interval: float = 0.01,
) -> None:
    while True:
        frame = reader.get_latest_frame()
        if frame is None:
            time.sleep(poll_interval)
            continue
        retargeted = retargeter.retarget_frame(frame)
        payload = streamer.build_message(retargeted)
        socket.send(payload)


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)

    if args.write_template_config:
        dst = write_template_config(args.config, DEFAULT_TEMPLATE_PATH)
        print(f"Template config written to {dst}")
        return 0

    reader = NokovReader(server_ip=args.server_ip)

    if args.list_skeletons:
        return print_skeletons(reader)

    retargeter = NokovGMRRetargeter(
        transform_config=args.transform_config,
        src_human=args.src_human,
        tgt_robot=args.tgt_robot,
        human_height=args.human_height,
        offset_to_ground=args.offset_to_ground,
    )
    streamer = NokovJointStreamer(topic="pose")

    context = None
    socket = None
    try:
        context = zmq.Context()
        socket = context.socket(zmq.PUB)
        socket.bind(f"tcp://*:{args.zmq_port}")
        time.sleep(0.1)

        warmup_seconds = max(0.0, float(args.calibrate_seconds))
        if warmup_seconds > 0.0:
            end_time = time.monotonic() + warmup_seconds
            while time.monotonic() < end_time:
                frame = reader.get_latest_frame()
                if frame is not None:
                    retargeter.retarget_frame(frame)
                time.sleep(0.01)

        run_stream_loop(reader=reader, retargeter=retargeter, streamer=streamer, socket=socket)
        return 0
    finally:
        if socket is not None:
            socket.close()
        if context is not None:
            context.term()


if __name__ == "__main__":
    raise SystemExit(main())

