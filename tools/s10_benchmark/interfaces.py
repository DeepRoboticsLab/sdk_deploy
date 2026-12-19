"""Check every generated drdds Python type and emit repeatable payloads."""
import pathlib
import sys
import drdds.msg
import drdds.srv
from rclpy.serialization import serialize_message, deserialize_message

messages = sorted(f.stem for f in pathlib.Path("src/drdds/msg").glob("*.msg"))
assert len(messages) == 20
classes = [getattr(drdds.msg, name) for name in messages]
classes += [drdds.srv.StdSrvInt32.Request, drdds.srv.StdSrvInt32.Response]
exchange = pathlib.Path(sys.argv[2]) if len(sys.argv) == 3 else None
if exchange and sys.argv[1] == 'write':
    exchange.mkdir(exist_ok=True)
for cls in classes:
    msg = cls()
    if isinstance(msg, drdds.msg.BatteryData):
        msg.header.frame_id = 837
        msg.data = [drdds.msg.BatteryDataValue(voltage=110, battery_temperature=[3.5, -4.0])]
    if isinstance(msg, drdds.msg.JointsDataCmd):
        for i,joint in enumerate(msg.data.joints_data):
            joint.kp = float(i)
            joint.kd = 0.25
    if isinstance(msg, drdds.srv.StdSrvInt32.Request):
        msg.command = -4
    if isinstance(msg, drdds.srv.StdSrvInt32.Response):
        msg.result = 293
    payload = serialize_message(msg)
    assert deserialize_message(payload, cls) == msg, cls
    if exchange:
        file = exchange / (cls.__name__ + '.cdr')
        if sys.argv[1] == 'write':
            file.write_bytes(payload)
        elif sys.argv[1] == 'read':
            assert deserialize_message(file.read_bytes(), cls) == msg, cls
        else:
            raise ValueError('Expected read or write')
    print(cls.__name__, len(payload))
