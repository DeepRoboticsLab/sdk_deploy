#!/usr/bin/env python3
"""Check the S10 UDP protocol on loopback without a physical gamepad or robot."""

import argparse
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import tempfile
import time


def exercise(sock):
    header = struct.Struct("<4BHHBB6x")
    destination = ("127.0.0.1", 30004)

    def send(seq, kind, cmd, items, *, source=0x91, split=False, reply=True):
        request = {"PatrolDevice": {"Type": kind, "Command": cmd, "Items": items}}
        body = json.dumps(request).encode()
        pieces = [body[:30], body[30:]] if split else [body]
        for index, chunk in enumerate(pieces):
            prefix = header.pack(0xEB, source, 0xEB, 0x90, len(body), seq, 1, index)
            sock.sendto(prefix + chunk, destination)
        if reply:
            packet, peer = sock.recvfrom(4096)
            response = packet[header.size:]
            expected = header.pack(0xEB, source, 0xEB, 0x90, len(response), seq, 1, 0)
            if peer != destination or packet[:header.size] != expected:
                raise AssertionError(f"UDP frame {seq} has a bad peer or header: {peer} {packet!r}")
            return response

    # Exercise both sender flags, fragmented JSON, G12 buttons and error replies.
    for seq, kind, cmd, items, result in [
        (1, 1048676, 5, {}, {"ErrorCode": 0}),
        (2, 1048581, 1048578, {"KeyList": ["G12_KEY_D"]}, {"ErrorCode": 0}),
        (3, 1048577, 1048578, {"X": 0}, {"ErrorCode": 2, "ErrorMessage": "Missing fields"}),
        (4, 1048676, 6, {}, {"ErrorCode": 1, "ErrorMessage": "Unknown command"}),
    ]:
        raw = send(seq, kind, cmd, items, source=0x90 if seq == 1 else 0x91, split=seq == 2)
        device = json.loads(raw)["PatrolDevice"]
        if (device["Type"], device["Command"], device["Items"]) != (kind, cmd, result) or not device["Time"]:
            raise AssertionError(f"Unexpected UDP reply: {device}")
    if send(5, 1048676, 5.0, {}) != b"JSON format parsing failed":
        raise AssertionError("Non-integer command was accepted")
    # Successful axis commands have no acknowledgement. Verify the decoded values in stdout.
    send(6, 1048577, 1048578, {"X": 0.25, "Y": -0.5, "Yaw": 0.125}, reply=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path,
                        default=Path("install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy"))
    args = parser.parse_args()
    if any(name != "lo" for _, name in socket.if_nameindex()):
        parser.error("Run inside an isolated container with --network none")
    env = dict(os.environ, ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="96")
    with tempfile.TemporaryDirectory() as folder, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(3)
        log = Path(folder) / "gamepad.log"
        with log.open("w") as out, subprocess.Popen(
            [args.binary.resolve(strict=True), "--gamepad"], env=env, stdout=out, stderr=subprocess.STDOUT
        ) as child:
            def wait_for(text):
                deadline = time.monotonic() + 8
                while text not in log.read_text():
                    if child.poll() is not None or time.monotonic() > deadline:
                        raise AssertionError(f"Missing {text!r} in rl_deploy output\n{log.read_text()}")
                    time.sleep(0.05)

            try:
                wait_for("UDP Server started")
                exercise(sock)
                wait_for("X=0.25 Y=-0.5 Yaw=0.125")
            finally:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    child.kill()
                    raise
            if child.returncode != 0 or "[MODE] Joint Damping" not in log.read_text():
                raise AssertionError(f"Gamepad mode failed (exit {child.returncode})\n{log.read_text()}")
    print("PASS S10 UDP heartbeat, split G12 key, error replies, axis values and shutdown")


if __name__ == "__main__":
    main()
