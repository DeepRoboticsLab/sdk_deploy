#!/usr/bin/env python3
"""Exercise installed S10 commands using synthetic sensors inside isolated Docker.

Use a dedicated Linux Docker container (--network none --ipc=private), no hardware
or shared IPC mounts. Source the ROS distro and this workspace's install/local_setup.bash.
Use the original build path, as the SDK looks up its model relative to __FILE__.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time


def guard():
    if sys.platform != "linux" or not Path("/.dockerenv").is_file():
        raise SystemExit("Refusing to run outside a dedicated Linux Docker container")
    # Docker Desktop may expose the kernel's inactive tunnel templates with network=none.
    inactive = {"tunl0", "gre0", "gretap0", "erspan0", "ip_vti0", "ip6_vti0",
                "sit0", "ip6tnl0", "ip6gre0"}
    for _, name in socket.if_nameindex():
        if name == "lo":
            continue
        if name not in inactive or int(Path("/sys/class/net", name, "flags").read_text(), 16) & 1:
            raise SystemExit("Refusing to run with external interfaces. Use docker --network none")
    if Path("/proc/net/route").read_text().splitlines()[1:]:
        raise SystemExit("Refusing to run with network routes")
    if not any(" /dev/shm " in line and " - tmpfs shm " in line
               for line in Path("/proc/self/mountinfo").read_text().splitlines()):
        raise SystemExit("Use Docker's private shared memory (--ipc=private)")


def exercise(node, proc, edited, input_mode):
    import rclpy
    from drdds.msg import BatteryData, BatteryDataValue, ImuData, JointsData, JointsDataCmd

    joints, imu, battery = JointsData(), ImuData(), BatteryData()
    imu.data.acc_z = 9.81
    battery.data = [BatteryDataValue(battery_level=85)]
    channels = [(node.create_publisher(type(msg), name, 10), msg)
                for name, msg in (("/JOINTS_DATA", joints), ("/IMU_DATA", imu),
                                  ("/BATTERY_DATA", battery))]
    if input_mode == "dds":
        from drdds.msg import Steer
        from std_msgs.msg import String
        steer = Steer()
        steer.data.x, steer.data.y, steer.data.yaw = .125, -.25, .0625
        channels.append((node.create_publisher(Steer, "/STEER", 10), steer))
        keys = node.create_publisher(String, "/GAMEPAD_KEY", 10)
        commands = {b"z": "G12_KEY_C", b"c": "G12_KEY_A", b"r": "G12_KEY_D"}
    # Match the calibration in S10Interface. Tilt the simulated encoders slightly
    # on every update to exercise the SDK's startup and freshness checks.
    offsets = [-35, -145, 156, 0, 35, -145, 156, 0, -35, 145, -156, 0, 35, 145, -156, 0]
    directions = [1, 1, -1, 1, 1, -1, 1, -1, -1, 1, -1, 1, -1, -1, 1, -1]
    reference = [.05, -.35, .65, 0, -.05, -.35, .65, 0, .05, .35, -.65, 0, -.05, .35, -.65, 0]
    positions = [(q - math.radians(d)) * s for q, d, s in zip(reference, offsets, directions)]
    kp, kd, wheel = (81, 2.1, .85) if edited else (80, 2, .8)
    counts = dict(idle=0, stand=0, ramp=0, steady=0, damping=0)
    measured = {}

    def mode(key):
        if input_mode == "dds":
            keys.publish(String(data=commands[key]))
        else:
            proc.stdin.write(key)
            proc.stdin.flush()

    def command(msg):
        data = msg.data.joints_data
        if len(data) != 16 or any(not math.isfinite(v) for j in data for v in
                                  (j.position, j.velocity, j.torque, j.kp, j.kd)):
            raise RuntimeError("Invalid joint command array")
        if data[0].control_word != 4:  # driver reset sequence
            return
        if any(j.control_word != 4 or (i % 4 == 3 and j.kp != 0)
               for i, j in enumerate(data)):
            raise RuntimeError("Invalid motor control or wheel gain")
        if data[0].kp == 0 and data[0].kd == 0:
            # The DDS user-command subscriptions appear after encoder initialization.
            if input_mode == "dds" and not keys.get_subscription_count():
                return
            counts["idle"] += 1
            if counts["idle"] == 12:
                mode(b"z")
        elif data[0].kp == 120:
            counts["stand"] += 1
            if counts["stand"] == 12:
                mode(b"c")
        elif data[0].kp == 0 and data[0].kd == 2:
            counts["damping"] += 1
        else:
            ramp = data[0].kp < kp
            if ramp and not 0.2 * kp - 1e-4 <= data[0].kp < kp:
                raise RuntimeError(f"Unexpected ramp gain {data[0].kp}")
            for i, j in enumerate(data):
                target_kp = 0 if i % 4 == 3 else (data[0].kp if ramp else kp)
                target_kd = (wheel if i % 4 == 3 else kd) * (1.5 if ramp else 1.0)
                if abs(j.kp - target_kp) > 1e-4 or abs(j.kd - target_kd) > 1e-4:
                    raise RuntimeError(f"Check --edited. Joint {i} has kp={j.kp}, kd={j.kd}")
            phase = "ramp" if ramp else "steady"
            if not counts[phase]:
                measured[phase] = {"leg_kp": data[0].kp, "leg_kd": data[0].kd,
                                   "wheel_kp": data[3].kp, "wheel_kd": data[3].kd}
            counts[phase] += 1
            if counts["steady"] == 16:
                mode(b"r")

    node.create_subscription(JointsDataCmd, "/JOINTS_CMD", command, 10)
    deadline = time.monotonic() + 25
    tick = 0
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            raise RuntimeError(f"rl_deploy exited early with code {proc.returncode}")
        tick += 1
        stamp = node.get_clock().now().to_msg()
        for joint, pos in zip(joints.data.joints_data, positions):
            joint.status_word = 1
            joint.position = pos + .001 * math.sin(tick * .01)
        for pub, msg in channels:
            msg.header.stamp = stamp
            pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=.004)
        if counts["steady"] >= 16 and counts["damping"] >= 4 and counts["ramp"] > 0:
            if not all(pub.get_subscription_count() for pub, _ in channels):
                raise RuntimeError("A sensor channel is not matched")
            return {"input": input_mode, "frames": counts, "sensor_updates": tick, "joints": 16,
                    "leg_kp": kp, "leg_kd": kd, "wheel_kd": wheel, "measured": measured}
    raise TimeoutError(f"No complete state sequence within 25 seconds: {counts}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=Path.cwd())
    parser.add_argument("--input", choices=("keyboard", "dds"), default="keyboard",
                        help="Match the RemoteCommandType selected when building main.cpp")
    parser.add_argument("--edited", action="store_true", help="Expect s10_bench.py's test gains")
    args = parser.parse_args()
    guard()
    ws = args.workspace.resolve()
    binary = ws / "install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy"
    for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "ROS_AUTOMATIC_DISCOVERY_RANGE",
                "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE"):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID="92", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    if os.environ.get("ROS_DISTRO") == "jazzy":
        os.environ.pop("ROS_LOCALHOST_ONLY", None)
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    else:
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
    import rclpy
    import drdds.msg
    Path(drdds.msg.__file__).resolve().relative_to(ws / "install/drdds")
    rclpy.init(args=[])
    node = rclpy.create_node("s10_isolated_smoke")
    try:
        with tempfile.TemporaryFile() as log:
            proc = subprocess.Popen([binary], cwd=ws, stdin=subprocess.PIPE,
                                    stdout=log, stderr=subprocess.STDOUT)
            try:
                result = exercise(node, proc, args.edited, args.input)
            finally:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                proc.stdin.close()
                log.seek(max(0, log.tell() - 8192))
                tail = log.read().decode(errors="replace")
                sys.stderr.write(tail)
            proc_status = proc.returncode
            if proc_status != 0:
                raise RuntimeError(f"rl_deploy failed to stop cleanly: {proc_status}")
            if args.input == "dds":
                if "[DDS] Steer X=0.125 Y=-0.25 Yaw=0.0625" not in tail:
                    raise RuntimeError("Missing STEER callback values in rl_deploy output")
                result["steer"] = {"x": .125, "y": -.25, "yaw": .0625}
            result["rl_deploy_sha256"] = hashlib.sha256(binary.read_bytes()).hexdigest()
            print(json.dumps(result))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
