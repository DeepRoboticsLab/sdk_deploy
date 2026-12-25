#!/usr/bin/env python3
"""Exercise S10 via keyboard or DDS inside Docker with --network none."""

import argparse
import os
from pathlib import Path
import pty
import signal
import socket
import subprocess
import sys
import tempfile
import time


def check_topics(node, dds):
    """Inspect the deployment process's endpoints, not the simulator's."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

    best_effort = ReliabilityPolicy.BEST_EFFORT
    reliable = ReliabilityPolicy.RELIABLE
    topics = {
        "/JOINTS_CMD": ("drdds/msg/JointsDataCmd", reliable, 10),
        "/JOINTS_DATA": ("drdds/msg/JointsData", best_effort, 10),
        "/IMU_DATA": ("drdds/msg/ImuData", best_effort, 5),
        "/BATTERY_DATA": ("drdds/msg/BatteryData", reliable, 10),
    }
    if dds:
        topics["/STEER"] = ("drdds/msg/Steer", reliable, 10)
        topics["/GAMEPAD_KEY"] = ("std_msgs/msg/String", reliable, 10)
    for name, (msg_type, reliability, depth) in topics.items():
        endpoints = (node.get_publishers_info_by_topic(name) if name == "/JOINTS_CMD"
                     else node.get_subscriptions_info_by_topic(name))
        if len(endpoints) != 1 or endpoints[0].node_name != "rl_deploy":
            raise AssertionError(f"Expected one rl_deploy endpoint on {name}: {endpoints}")
        endpoint = endpoints[0]
        qos = endpoint.qos_profile
        print(f"QoS {name} {endpoint.topic_type} {qos.reliability.name} "
              f"{qos.durability.name} history={qos.history.name} depth={qos.depth}", flush=True)
        if (endpoint.topic_type != msg_type or qos.reliability != reliability
                or qos.durability != DurabilityPolicy.VOLATILE):
            raise AssertionError(f"Wrong type or QoS on {name}: {endpoint}")
        # Some RMWs report UNKNOWN for remote history and do not expose queue depth.
        if qos.history != HistoryPolicy.UNKNOWN and (
                qos.history != HistoryPolicy.KEEP_LAST or qos.depth != depth):
            raise AssertionError(f"Expected KEEP_LAST({depth}) on {name}: {qos}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path,
                        default=Path("install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy"))
    parser.add_argument("--kp", type=float, nargs=4, default=[80, 80, 80, 0])
    parser.add_argument("--kd", type=float, nargs=4, default=[2, 2, 2, 0.8])
    parser.add_argument("--dds", action="store_true", help="Use /STEER and /GAMEPAD_KEY")
    args = parser.parse_args()
    if {name for _, name in socket.if_nameindex()} != {"lo"}:
        parser.error("Only loopback is allowed. Run inside Docker with --network none")
    binary = args.binary.resolve(strict=True)

    # Keep the test graph local even if the caller sourced a robot workspace.
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = "97"
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "interface/robot/simulation"))
    import mujoco_simulation_ros2 as sim
    import numpy as np
    import rclpy
    from drdds.msg import Steer
    from std_msgs.msg import String

    sim.USE_VIEWER = False
    kp, kd = np.tile([args.kp, args.kd], (1, 4))
    kp[3::4] = 0  # S10Interface always uses wheel velocity control.
    ramp, steady = 150, 50

    class Finished(Exception):
        pass

    class Probe(sim.MuJoCoSimulationNode):
        def __init__(self):
            super().__init__()
            self.phase = "idle"
            self.frames = 0
            self.actions = []
            self.heights = []
            if args.dds:
                self.steer = self.create_publisher(Steer, "/STEER", 10)
                self.keys = self.create_publisher(String, "/GAMEPAD_KEY", 10)
            self.deadline = time.monotonic() + 30
            self.create_timer(0.2, self.watchdog)

        def key(self, keyboard, dds):
            if args.dds:
                self.keys.publish(String(data=dds))
            else:
                os.write(master, keyboard)

        def watchdog(self):
            if child.poll() is not None:
                raise RuntimeError(f"rl_deploy exited early ({child.returncode})")
            if time.monotonic() > self.deadline:
                raise TimeoutError(f"phase={self.phase}, RL frames={self.frames}")
            if args.dds:
                msg = Steer()
                if self.phase == "RL" and self.frames >= ramp:
                    msg.data.x = 0.125
                self.steer.publish(msg)
            if self.phase == "idle":
                self.key(b"z", "G12_KEY_C")

        def _cmd_callback(self, msg):
            if len(msg.data.joints_data) != 16:
                raise ValueError("Expected 16 commands")
            super()._cmd_callback(msg)
            gains = np.vstack((self.kp_cmd.T, self.kd_cmd.T))
            action = np.concatenate((self.pos_cmd.ravel(), self.vel_cmd.ravel()))
            for values in (gains, action, self.tau_ff, self.data.qpos, self.data.qvel):
                if not np.isfinite(values).all():
                    raise ValueError(f"Non-finite command or simulation state in {self.phase}")

            # The standing controller uses kp=120. Request RL only once it is active.
            if self.phase == "idle":
                if gains[0, 0] == 120:
                    self.phase = "standing"
                    self.key(b"c", "G20_KEY_L2")
                return
            if self.phase == "standing":
                if gains[0, 0] == 120:
                    return
                check_topics(self, args.dds)
                self.phase = "RL"
            if self.phase == "damping":
                if not gains[0].any() and np.all(gains[1] > 0):
                    raise Finished
                return

            i = self.frames
            expected = [kp * (0.2 + 0.8 * i / ramp), kd * 1.5] if i < ramp else [kp, kd]
            np.testing.assert_allclose(gains, expected, rtol=1e-6, atol=1e-6,
                                       err_msg=f"Wrong /JOINTS_CMD gains at RL frame {i}")
            if i in (0, ramp):
                print(f"RL[{i}] /JOINTS_CMD kp={gains[0]} kd={gains[1]}", flush=True)
            if i >= ramp:
                self.actions.append(action)
                self.heights.append(float(self.data.qpos[2]))
            self.frames += 1
            if self.frames == ramp + steady:
                # Exit RL first so the policy worker is joined before SIGINT.
                self.phase = "damping"
                self.key(b"r", "G12_KEY_D")

    cmd = [str(binary)] + (["--dds"] if args.dds else [])
    print(f"cmd={cmd} MuJoCo={sim.mujoco.__version__} localhost domain=97", flush=True)
    rclpy.init(args=[])
    node = Probe()
    master, slave = pty.openpty()
    try:
        with tempfile.TemporaryFile(mode="w+") as log, subprocess.Popen(
                cmd, stdin=slave, stdout=log if args.dds else None) as child:
            try:
                node.start()  # Original physics, torque loop, IMU and joint publishers.
            except Finished:
                child.send_signal(signal.SIGINT)
                child.wait(timeout=5)
            else:
                raise RuntimeError(f"Simulation stopped prematurely in {node.phase}")
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()
                if args.dds:
                    log.seek(0)
                    output = log.read()
                    print(output, end="", flush=True)
        if child.returncode != 0:
            raise RuntimeError(f"rl_deploy exit status {child.returncode}")
        if args.dds and "[DDS] Steer X=0.125 Y=0 Yaw=0" not in output:
            raise AssertionError("Missing /STEER input in rl_deploy log")
        span = float(np.ptp(node.actions, axis=0).max())
        if span <= 1e-5:
            raise ValueError("Static position and velocity commands after ramp")
        low, high = min(node.heights), max(node.heights)
        if low <= sim.TRACK_START_BASE_POS[2]:
            raise ValueError(f"Base at or below starting height in steady control: {low:.4f} m")
        print(f"PASS joints=16 ramp={ramp} steady={steady} max_action_span={span:.6g} "
              f"base_z_m=[{low:.4f},{high:.4f}] sim_time={node.timestamp:.3f}s exit={child.returncode}")
    finally:
        os.close(slave)
        os.close(master)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
