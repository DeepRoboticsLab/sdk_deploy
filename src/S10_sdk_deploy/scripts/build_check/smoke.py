"""Run ONLY in an isolated simulation VM with no robot connected."""
import os, signal, subprocess, time, sys
assert os.environ.get("ROS_LOCALHOST_ONLY")=="1" and os.environ.get("ROS_DOMAIN_ID")=="114"
import rclpy
from rclpy.qos import qos_profile_sensor_data
from drdds.msg import JointsData, ImuData, BatteryData, JointsDataCmd, Steer, BatteryDataValue
from std_msgs.msg import String
rclpy.init()
n=rclpy.create_node("simulated_s10")
pub=n.create_publisher(JointsData,"/JOINTS_DATA",qos_profile_sensor_data)
imu=n.create_publisher(ImuData,"/IMU_DATA",qos_profile_sensor_data)
bat=n.create_publisher(BatteryData,"/BATTERY_DATA",10)
axes=n.create_publisher(Steer,"/STEER",10)
key=n.create_publisher(String,"/GAMEPAD_KEY",10)
observed=[]
def callback(msg):
    observed.append(tuple(j.control_word for j in msg.data.joints_data))
n.create_subscription(JointsDataCmd,"/JOINTS_CMD",callback,10)
p=subprocess.Popen([sys.argv[1]],stdin=subprocess.DEVNULL)
j=JointsData()
m=ImuData()
m.data.acc_z=9.81
t=Steer()
b=BatteryData()
b.data=[BatteryDataValue(battery_level=98)]
start=time.monotonic()
i=0
try:
    while p.poll() is None and time.monotonic()-start<6:
        i+=1
        j.header.stamp=m.header.stamp=n.get_clock().now().to_msg()
        for joint in j.data.joints_data:
            joint.status_word=1
            joint.position=0.001*(i%11)
        pub.publish(j)
        imu.publish(m)
        if i%8==0:
            bat.publish(b)
            axes.publish(t)
            key.publish(String(data="TEST_ONLY"))
        rclpy.spin_once(n,timeout_sec=0.004)
        if len(observed)>40 and time.monotonic()-start>2.5: break
finally:
    if p.poll() is None: p.send_signal(signal.SIGINT)
    try: p.wait(timeout=5)
    except subprocess.TimeoutExpired:
        p.kill()
        p.wait()
        raise
    n.destroy_node()
    rclpy.shutdown()
print("exit",p.returncode,"ticks",i,"outputs",len(observed),"words",sorted({v[0] for v in observed}))
assert p.returncode==0 and len(observed)>10 and all(len(set(v))==1 for v in observed)
