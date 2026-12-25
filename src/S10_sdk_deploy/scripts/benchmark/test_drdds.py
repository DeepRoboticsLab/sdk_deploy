#!/usr/bin/env python3
"""Check every generated drdds message and both directions of each service."""
from pathlib import Path
from rclpy.serialization import deserialize_message, serialize_message
import drdds.msg
import drdds.srv


def check(msg_type):
    msg = msg_type()
    if deserialize_message(serialize_message(msg), msg_type) != msg:
        raise AssertionError(f"Failed round trip for {msg_type}")
    print("PASS", msg_type.__name__)


for path in sorted(Path("src/drdds/msg").glob("*.msg")):
    check(getattr(drdds.msg, path.stem))
for path in sorted(Path("src/drdds/srv").glob("*.srv")):
    service = getattr(drdds.srv, path.stem)
    check(service.Request)
    check(service.Response)
