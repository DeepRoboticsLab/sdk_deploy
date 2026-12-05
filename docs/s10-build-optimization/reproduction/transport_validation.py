"""Exercise all six SDK ROS wire types through standard and fixed transports."""
import collections
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np
import rclpy
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy, QoSProfile
from rosidl_parser.definition import BasicType, NamespacedType, AbstractNestedType, AbstractString
from rosidl_runtime_py.utilities import get_message
from drdds.msg import JointsData, JointsDataCmd, ImuData, BatteryData, Steer
from std_msgs.msg import String
from validation_build import ROOT, build_client

from validation_paths import OUT as EVIDENCE
OUT=EVIDENCE/'transport';OUT.mkdir(parents=True,exist_ok=True)
def value(t):
    if isinstance(t,BasicType):
        if t.typename in ('boolean','bool'):return True
        return 1.25 if t.typename in ('float','double','long double') else 7
    if isinstance(t,AbstractString):return '测试 UTF-8 / G12_KEY_C'
    if isinstance(t,NamespacedType):return filled(get_message('/'.join((*t.namespaces,t.name))))
    if isinstance(t,AbstractNestedType):return [value(t.value_type) for _ in range(getattr(t,'size',3))]
    raise TypeError(t)
def filled(cls):
    msg=cls()
    for field,t in zip(msg.get_fields_and_field_types(),msg.SLOT_TYPES):setattr(msg,field,value(t))
    return msg

types={'joints':JointsData,'command':JointsDataCmd,'imu':ImuData,'battery':BatteryData,'steer':Steer,'key':String}
reports={}
for label in ('standard','fixed','fixed-best-effort'):
    binary=build_client(ROOT/'transport_probe.cpp',OUT/label,
                        definitions=['-DSTANDARD_ROS'] if label=='standard' else [])
    rclpy.init();node=rclpy.create_node('transport_driver')
    expected={k:filled(v) for k,v in types.items()}
    sent={k:collections.deque() for k in types};received=collections.Counter();latencies=[];errors=[]
    performance=False;sequence_times={};performance_received=set()
    def callback(name,msg):
        if performance:
            if name!='command':errors.append('unexpected performance type');return
            if msg.data!=expected[name].data or msg.header.stamp!=expected[name].header.stamp:errors.append(name)
            sequence=msg.header.frame_id
            if sequence in performance_received or sequence not in sequence_times:errors.append('sequence');return
            performance_received.add(sequence)
            latencies.append((time.monotonic()-sequence_times[sequence])*1000)
            return
        if msg!=expected[name]:errors.append(name)
        if sent[name]:latencies.append((time.monotonic()-sent[name].popleft())*1000)
        received[name]+=1
    subs=[node.create_subscription(cls,'/probe/out/'+name,lambda msg,n=name:callback(n,msg),10)
          for name,cls in types.items()]
    pubs={name:node.create_publisher(cls,'/probe/in/'+name,
          QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
          if label=='fixed-best-effort' and name in ('joints','imu') else 10) for name,cls in types.items()}
    log=(OUT/f'{label}.log').open('w')
    process=subprocess.Popen([str(binary)],stdout=log,stderr=subprocess.STDOUT,
       env=dict(os.environ,S10_SENSOR_RELIABILITY='best_effort' if label=='fixed-best-effort' else 'reliable'))
    try:
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.01)
            if all(p.get_subscription_count()==1 for p in pubs.values()) and all(node.count_publishers('/probe/out/'+n)==1 for n in types):break
        assert all(p.get_subscription_count()==1 for p in pubs.values()),'discovery timeout'
        qos=[]
        for name in types:
            for info in node.get_subscriptions_info_by_topic('/probe/in/'+name):
                q=info.qos_profile
                expected_qos=ReliabilityPolicy.BEST_EFFORT if label=='fixed-best-effort' and name in ('joints','imu') else ReliabilityPolicy.RELIABLE
                assert q.reliability==expected_qos and q.durability==DurabilityPolicy.VOLATILE
                qos.append({'type':name,'reliable':q.reliability==ReliabilityPolicy.RELIABLE,'volatile':True})
        # First validate every wire type without allowing KEEP_LAST queue
        # overflow in the Python test driver to hide a payload error.
        for batch in range(100):
            for name,pub in pubs.items():
                sent[name].append(time.monotonic());pub.publish(expected[name])
            deadline=time.monotonic()+2
            while any(sent.values()) and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=0.0)
            assert not any(sent.values()),'functional echo timeout'
        functional_received=dict(received)
        performance=True;latencies.clear()
        started=time.monotonic();next_tick=started;rounds=0
        while rounds<800:
            now=time.monotonic()
            if now>=next_tick:
                expected['command'].header.frame_id=rounds
                sequence_times[rounds]=time.monotonic();pubs['command'].publish(expected['command'])
                # Avoid a burst after an OS scheduling pause: the production
                # timerfd loop also coalesces expired ticks rather than replaying
                # every missed control cycle into a depth-10 DDS queue.
                rounds+=1;next_tick=now+.005
            rclpy.spin_once(node,timeout_sec=0.0)
        deadline=time.monotonic()+3
        while len(performance_received)<rounds and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=0.0)
        elapsed=time.monotonic()-started
        report={'functional_sent_per_type':100,'functional_received':functional_received,
                'command_rate_hz':200,'command_sent':rounds,'command_received':len(performance_received),
                'command_missing':rounds-len(performance_received),'elapsed_seconds':elapsed,
                'payload_mismatches':len(errors),'retained_shared_ptr_echo':True,'qos':qos,
                'roundtrip_ms':{'median':float(np.median(latencies)),'p95':float(np.percentile(latencies,95)),
                                'p99':float(np.percentile(latencies,99)),'max':float(max(latencies))}}
        # Message equivalence is mandatory. Loss/latency are observations on
        # this non-real-time cloud host, compared against unmodified rclcpp.
        assert not errors,report
        reports[label]=report
    finally:
        process.send_signal(signal.SIGUSR1)
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:process.kill();process.wait()
        log.close();node.destroy_node();rclpy.shutdown()
        assert process.returncode==0,process.returncode
(OUT/'result.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2))
print(json.dumps(reports,ensure_ascii=False,indent=2))
