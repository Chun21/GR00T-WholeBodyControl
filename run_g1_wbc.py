#!/usr/bin/env python3
"""
G1 Whole-Body Control CLI - Natural language to ZMQ commands for GR00T-WholeBodyControl

Wire format (ZMQPackedMessageSubscriber):
  [topic_prefix] [1280-byte JSON header (null-padded)] [concatenated binary fields]

JSON header:
  { "v": 1, "endian": "le", "count": N,
    "fields": [
      { "name": "start", "dtype": "bool", "shape": [1] },
      ...
    ]
  }
"""

import argparse
import zmq
import time
import struct
import json
from pathlib import Path

BASE_DIR = Path("/home/chunyu/programs/GR00T-WholeBodyControl")
HEADER_SIZE = 1280

# Locomotion modes (from LocalMotionKPlanner.hpp)
LOCOMOTION_MODES = {
    "IDLE": 0,
    "STAND": 1,
    "WALK_FORWARD": 2,
    "WALK_BACKWARD": 3,
    "WALK_LEFT": 4,
    "WALK_RIGHT": 5,
    "WALK_ROTATE_LEFT": 6,
    "WALK_ROTATE_RIGHT": 7,
    "SQUAT": 8,
    "KNEEL": 9,
    "SIT": 10,
    "LIE_DOWN": 11,
    "STAND_UP": 12,
    "WAVE": 13,
    "DANCE": 14,
}

def create_packed_message(topic: str, fields: list) -> bytes:
    """
    Create a packed message with topic + JSON header + binary data.
    
    fields: [(name, dtype, shape, value), ...]
    dtype: "bool", "i32", "f32", "f64", etc.
    shape: [N] for arrays, [] or [1] for scalars
    value: scalar or list of values
    """
    # Build header
    header_obj = {
        "v": 1,
        "endian": "le",
        "fields": []
    }
    
    binary_data = b''
    
    for name, dtype, shape, value in fields:
        header_obj["fields"].append({
            "name": name,
            "dtype": dtype,
            "shape": shape
        })
        
        # Pack binary data
        if dtype == "bool":
            if isinstance(value, bool):
                binary_data += struct.pack('B', 1 if value else 0)
            else:
                binary_data += struct.pack('B', 1 if value else 0)
        elif dtype == "i32":
            if isinstance(value, (list, tuple)):
                for v in value:
                    binary_data += struct.pack('<i', int(v))
            else:
                binary_data += struct.pack('<i', int(value))
        elif dtype == "f32":
            if isinstance(value, (list, tuple)):
                for v in value:
                    binary_data += struct.pack('<f', float(v))
            else:
                binary_data += struct.pack('<f', float(value))
        elif dtype == "f64":
            if isinstance(value, (list, tuple)):
                for v in value:
                    binary_data += struct.pack('<d', float(v))
            else:
                binary_data += struct.pack('<d', float(value))
    
    # Create JSON header (null-padded to 1280 bytes)
    header_json = json.dumps(header_obj)
    header_bytes = header_json.encode('utf-8')
    if len(header_bytes) > HEADER_SIZE:
        raise ValueError(f"Header too large: {len(header_bytes)} > {HEADER_SIZE}")
    header_bytes = header_bytes.ljust(HEADER_SIZE, b'\x00')
    
    # Combine: topic + header + binary data
    message = topic.encode('utf-8') + header_bytes + binary_data
    return message

def send_command(zmq_host: str, zmq_port: int, start: bool, stop: bool, planner: bool, verbose: bool = True):
    """Send command message to start/stop control"""
    context = zmq.Context()
    socket = context.socket(zmq.PUB)
    # Set SO_REUSEADDR to allow quick restart
    socket.setsockopt(zmq.LINGER, 0)
    # PUB must BIND, not connect - GR00T subscribers connect to us
    socket.bind(f"tcp://*:{zmq_port}")
    
    time.sleep(0.5)  # Let subscribers connect
    
    # Create packed message
    fields = [
        ("start", "bool", [1], start),
        ("stop", "bool", [1], stop),
        ("planner", "bool", [1], planner),
    ]
    message = create_packed_message("command", fields)
    
    socket.send(message)
    
    if verbose:
        print(f"[command] start={start}, stop={stop}, planner={planner}")
        print(f"  Message size: {len(message)} bytes (topic + {HEADER_SIZE} header + data)")
    
    time.sleep(0.2)
    socket.close()
    context.term()
    time.sleep(0.1)  # Let port release

def send_planner(zmq_host: str, zmq_port: int, mode: int, movement: list, facing: list, speed: float = -1.0, height: float = -1.0):
    """Send planner movement command"""
    context = zmq.Context()
    socket = context.socket(zmq.PUB)
    # PUB must BIND, not connect - GR00T subscribers connect to us
    socket.bind(f"tcp://{zmq_host}:{zmq_port}")
    
    time.sleep(0.5)
    
    # Create packed message
    fields = [
        ("mode", "i32", [1], mode),
        ("movement", "f32", [3], movement),
        ("facing", "f32", [3], facing),
        ("speed", "f32", [1], speed),
        ("height", "f32", [1], height),
    ]
    message = create_packed_message("planner", fields)
    
    socket.send(message)
    
    print(f"[planner] mode={mode}, movement={movement}, facing={facing}, speed={speed}, height={height}")
    
    time.sleep(0.2)
    socket.close()
    context.term()

def parse_command(command: str) -> dict:
    """Parse natural language command to planner parameters"""
    cmd = command.strip()
    
    # Default
    mode = LOCOMOTION_MODES["IDLE"]
    movement = [0.0, 0.0, 0.0]
    facing = [1.0, 0.0, 0.0]  # Forward
    speed = 0.5
    height = -1.0
    do_stop = False
    
    if "停" in cmd or "停止" in cmd:
        do_stop = True
        mode = LOCOMOTION_MODES["IDLE"]
        movement = [0, 0, 0]
        speed = -1
    
    if "前" in cmd and "走" in cmd:
        mode = LOCOMOTION_MODES["WALK_FORWARD"]
        movement = [1.0, 0.0, 0.0]
    elif "后" in cmd and "走" in cmd:
        mode = LOCOMOTION_MODES["WALK_BACKWARD"]
        movement = [-1.0, 0.0, 0.0]
    elif "左" in cmd and "走" in cmd:
        mode = LOCOMOTION_MODES["WALK_LEFT"]
        movement = [0.0, 1.0, 0.0]
    elif "右" in cmd and "走" in cmd:
        mode = LOCOMOTION_MODES["WALK_RIGHT"]
        movement = [0.0, -1.0, 0.0]
    elif "挥手" in cmd or "招手" in cmd:
        mode = LOCOMOTION_MODES["WAVE"]
        movement = [0.0, 0.0, 0.0]
    elif "跳舞" in cmd:
        mode = LOCOMOTION_MODES["DANCE"]
        movement = [0.0, 0.0, 0.0]
    elif "蹲" in cmd:
        mode = LOCOMOTION_MODES["SQUAT"]
        movement = [0.0, 0.0, 0.0]
    elif "站" in cmd:
        mode = LOCOMOTION_MODES["STAND"]
        movement = [0.0, 0.0, 0.0]
    
    return {
        "mode": mode, 
        "movement": movement, 
        "facing": facing, 
        "speed": speed,
        "height": height,
        "stop": do_stop
    }

def cmd_preview(args):
    """Preview command"""
    result = parse_command(args.command)
    print(f"Profile: {args.profile}")
    print(f"Command: {args.command}")
    print(f"Parsed result: {result}")
    print(f"\nWould send to 127.0.0.1:5556:")
    print(f"  [command] start=True, planner=True")
    print(f"  [planner] mode={result['mode']}, movement={result['movement']}, facing={result['facing']}")

def cmd_execute(args):
    """Execute command"""
    zmq_host = "127.0.0.1"
    zmq_port = 5556
    
    result = parse_command(args.command)
    print(f"Executing: {args.command}")
    print(f"Profile: {args.profile}")
    
    # Step 1: Send start command
    print("\nStep 1: Starting control...")
    send_command(zmq_host, zmq_port, start=True, stop=False, planner=True)
    time.sleep(0.2)
    
    # Step 2: Send planner command
    print("Step 2: Sending movement command...")
    send_planner(
        zmq_host, zmq_port,
        mode=result["mode"],
        movement=result["movement"],
        facing=result["facing"],
        speed=result.get("speed", -1.0),
        height=result.get("height", -1.0)
    )
    
    # Check if stop was requested
    if result.get("stop"):
        print("Step 3: Stopping...")
        send_command(zmq_host, zmq_port, start=False, stop=True, planner=False)
    
    print("\n✓ Commands sent successfully")

def cmd_stop(args):
    """Stop all actions"""
    zmq_host = "127.0.0.1"
    zmq_port = 5556
    
    print(f"Stopping all actions (profile: {args.profile})")
    send_command(zmq_host, zmq_port, start=False, stop=True, planner=False)
    print("✓ Stop command sent")

def main():
    parser = argparse.ArgumentParser(description="G1 Whole-Body Control CLI")
    subparsers = parser.add_subparsers(dest="action", required=True)
    
    # Preview command
    preview_parser = subparsers.add_parser("preview", help="Preview command")
    preview_parser.add_argument("--profile", choices=["sim", "real"], default="real")
    preview_parser.add_argument("--command", required=True)
    preview_parser.add_argument("--disable-network", action="store_true")
    preview_parser.set_defaults(func=cmd_preview)
    
    # Execute command
    exec_parser = subparsers.add_parser("execute", help="Execute command")
    exec_parser.add_argument("--profile", choices=["sim", "real"], default="real")
    exec_parser.add_argument("--command", required=True)
    exec_parser.set_defaults(func=cmd_execute)
    
    # Stop command
    stop_parser = subparsers.add_parser("stop", help="Stop all actions")
    stop_parser.add_argument("--profile", choices=["sim", "real"], default="real")
    stop_parser.set_defaults(func=cmd_stop)
    
    args = parser.parse_args()
    args.func(args)

if __name__ == "__main__":
    main()
