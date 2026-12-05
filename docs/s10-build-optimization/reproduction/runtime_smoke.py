"""Run the production executable against the upstream headless MuJoCo simulator."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import pty
import signal
import socket
import struct
import subprocess
import time

import numpy as np
import rclpy
import mujoco

p=argparse.ArgumentParser()
p.add_argument('--workspace',type=Path,required=True)
p.add_argument('--binary',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
p.add_argument('--kp',type=float,required=True)
p.add_argument('--kd',type=float,required=True)
p.add_argument('--duration',type=float,default=25)
p.add_argument('--input',choices=['keyboard','dds','gamepad'],default='keyboard')
p.add_argument('--sensor-reliability',choices=['reliable','best_effort'],default='reliable')
a=p.parse_args()
r=a.workspace.resolve()/'src/S10_sdk_deploy'
a.output.mkdir(parents=True,exist_ok=True)
spec=importlib.util.spec_from_file_location('s10_sim',r/'interface/robot/simulation/mujoco_simulation_ros2.py')
sim=importlib.util.module_from_spec(spec)
spec.loader.exec_module(sim)
sim.USE_VIEWER=False
samples=[]

class InstrumentedSimulator(sim.MuJoCoSimulationNode):
    def create_publisher(self, msg_type, topic, qos, **kwargs):
        if a.sensor_reliability=='best_effort' and topic in ('/IMU_DATA','/JOINTS_DATA'):
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            qos=QoSProfile(depth=200,reliability=ReliabilityPolicy.BEST_EFFORT)
        return super().create_publisher(msg_type,topic,qos,**kwargs)
    def _cmd_callback(self,msg):
        super()._cmd_callback(msg)
        samples.append([time.monotonic()-started,
                        [float(j.kp) for j in msg.data.joints_data],
                        [float(j.kd) for j in msg.data.joints_data]])

rclpy.init()
node=InstrumentedSimulator(xml_path=str(r/'S10_description/s10_mjcf/mjcf/S10.xml'))
if a.input=='dds':
    from std_msgs.msg import String
    from drdds.msg import Steer
    key_pub=node.create_publisher(String,'/GAMEPAD_KEY',10)
    steer_pub=node.create_publisher(Steer,'/STEER',10)
udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM) if a.input=='gamepad' else None
if udp: udp.setblocking(False)
udp_responses=[]
packet_id=0
def send_packet(items,kind=1048581,command=1048578):
    global packet_id
    packet_id+=1
    body=json.dumps({'PatrolDevice':{'Items':items,'Type':kind,'Command':command}}).encode()
    header=struct.pack('<4BHH8B',0xeb,0x90,0xeb,0x90,len(body),packet_id,1,0,1,0,0,0,0,0)
    udp.sendto(header+body,('127.0.0.1',30004))
def send_key(key):
    if a.input=='keyboard':os.write(master,key)
    elif a.input=='dds':key_pub.publish(String(data={b'z':'G12_KEY_C',b'c':'G12_KEY_A',b'r':'G12_KEY_D'}[key]))
    else:send_packet({'KeyList':[{b'z':'G12_KEY_C',b'c':'G12_KEY_A',b'r':'G12_KEY_D'}[key]]})
master,slave=pty.openpty()
logpath=a.output/'deployment.log'
log=logpath.open('wb')
started=time.monotonic()
proc=subprocess.Popen([str(a.binary.resolve())],stdin=slave,stdout=log,stderr=subprocess.STDOUT,
                      start_new_session=True,env=dict(os.environ,S10_SENSOR_RELIABILITY=a.sensor_reliability))
os.close(slave)
step=0
sent_stand=sent_rl=sent_damping=False
rl_time=None
finite=True
base_heights=[]
try:
    next_step=started
    last_heartbeat=started
    while time.monotonic()-started<a.duration and proc.poll() is None:
        now=time.monotonic()
        if now>=next_step:
            step+=1
            node._apply_joint_torque()
            mujoco.mj_step(node.model,node.data)
            node.timestamp=step*sim.DT
            if step%5==0: node._publish_robot_state(step)
            if step%100==0:
                base_heights.append([now-started,float(node.data.qpos[2])])
                finite=finite and bool(np.isfinite(node.data.qpos).all())
            next_step=now+sim.DT
        rclpy.spin_once(node,timeout_sec=0.0)
        content=logpath.read_text(errors='replace') if step%100==0 else ''
        ready=('KEYBOARD TELEOP' in content if a.input=='keyboard' else
               (key_pub.get_subscription_count()>0 and 'DDS' in content if a.input=='dds' else 'GAMEPAD TELEOP' in content))
        if udp and sent_stand:
            if now-last_heartbeat>.5:
                send_packet({},1048676,5);last_heartbeat=now
            try: udp_responses.append(udp.recv(65535).hex())
            except BlockingIOError: pass
        if not sent_stand and ready:
            send_key(b'z'); sent_stand=True
        if not sent_rl and 'standup_state' in content and now-started>8:
            send_key(b'c'); sent_rl=True; rl_time=now
        if sent_rl and not sent_damping and rl_time and now-rl_time>8:
            send_key(b'r');sent_damping=True
        time.sleep(0.0001)
finally:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try: proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill();proc.wait()
    log.close();os.close(master)
    if udp: udp.close()
    node.destroy_node();rclpy.shutdown()

leg=[i for i in range(16) if i%4!=3]
wheel=[3,7,11,15]
matching=[s for s in samples if
          all(abs(s[1][i]-a.kp)<1e-4 and abs(s[2][i]-a.kd)<1e-5 for i in leg) and
          all(abs(s[1][i])<1e-6 and abs(s[2][i]-0.8)<1e-5 for i in wheel)]
content=logpath.read_text(errors='replace')
result=dict(input=a.input,sensor_reliability=a.sensor_reliability,udp_response_count=len(udp_responses),command_messages=len(samples),gain_match_messages=len(matching),
            sent_stand=sent_stand,sent_rl=sent_rl,sent_damping=sent_damping,
            finite_qpos=finite,physics_steps=step,exit_code=proc.returncode,
            entered_rl='------------> rl_control' in content,
            entered_damping='------------> joint_damping' in content,
            expected_kp=a.kp,expected_kd=a.kd,
            base_height_min=min((v for _,v in base_heights),default=None),
            base_height_max=max((v for _,v in base_heights),default=None))
(a.output/'result.json').write_text(json.dumps(result,indent=2))
(a.output/'commands.json').write_text(json.dumps(samples))
(a.output/'base_heights.json').write_text(json.dumps(base_heights))
print(json.dumps(result,indent=2))
if not (matching and finite and result['entered_rl'] and result['entered_damping'] and proc.returncode==0):
    raise SystemExit(1)
