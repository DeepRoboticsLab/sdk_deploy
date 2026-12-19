"""Publish test telemetry to an isolated callback probe, never a robot."""
import os
from pathlib import Path
import subprocess
import time

import rclpy
from drdds.msg import BatteryData, BatteryDataValue, Steer

if not (Path('/.dockerenv').exists() and os.listdir('/sys/class/net') == ['lo']
        and os.environ.get('ROS_LOCALHOST_ONLY') == '1' and Path.cwd() == Path('/tmp/candidate')):
    raise RuntimeError('Expected isolated callback test container')

rclpy.init()
node = rclpy.create_node('s10_callback_test')
steer = node.create_publisher(Steer, '/STEER', 10)
battery = node.create_publisher(BatteryData, '/BATTERY_DATA', 10)
axes = Steer()
axes.data.x, axes.data.y, axes.data.yaw = 0.25, -0.125, 0.5
state = BatteryData(data=[BatteryDataValue(battery_level=67)])
proc = subprocess.Popen(['install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy'])
try:
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline and proc.poll() is None:
        steer.publish(axes)
        battery.publish(state)
        rclpy.spin_once(node, timeout_sec=0.05)
    if proc.wait(timeout=2) != 0:
        raise RuntimeError('Callback probe failed')
finally:
    if proc.poll() is None:
        proc.kill()
        proc.wait()
    node.destroy_node()
    rclpy.shutdown()
