"""Exercise the installed node against the supplied simulator in an offline container."""
import os, sys, subprocess, time, pty, pathlib
import numpy as np
import rclpy
if (not os.path.isfile('/.dockerenv') or os.listdir('/sys/class/net') != ['lo']
        or os.getenv('ROS_LOCALHOST_ONLY') != '1'):
    raise RuntimeError('Use only in an isolated, network-disabled test container')
sys.path.insert(0, 'src/S10_sdk_deploy/interface/robot/simulation')
import mujoco_simulation_ros2 as sim
sim.USE_VIEWER = False
target = np.array([float(sys.argv[1]),80,80,0]*4)
deriv = np.array([float(sys.argv[2]),2,2,.8]*4)
class TestNode(sim.MuJoCoSimulationNode):
    def __init__(self):
        self.frames=[]
        super().__init__()
    def _cmd_callback(self, msg):
        super()._cmd_callback(msg)
        self.frames.append((self.kp_cmd.flatten(), self.kd_cmd.flatten()))
rclpy.init()
node = TestNode()
master,slave = pty.openpty()
gamepad = None
if '--dds' in sys.argv:
    from std_msgs.msg import String
    keys = node.create_publisher(String, '/GAMEPAD_KEY', 10)
    def send_key(key):
        keys.publish(String(data={'z':'G20_KEY_L1','c':'G20_KEY_L2','x':'G20_KEY_R1'}[key]))
elif '--gamepad' in sys.argv:
    import json, socket, struct
    gamepad = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    def send_key(key):
        name = {'z':'G12_KEY_C','c':'G12_KEY_A','x':'G12_KEY_B'}[key]
        body = json.dumps({'PatrolDevice': {'Type':1048581, 'Command':1048578,
                           'Items':{'KeyList':[name]}}}).encode()
        header = struct.pack('<4sHHB7x',bytes.fromhex('eb91eb90'),len(body),1,1)
        gamepad.sendto(header + body, ('127.0.0.1',30004))
else:
    def send_key(key):
        os.write(master,key.encode())
log = pathlib.Path('loopback-node.log')
with log.open('w') as out:
    proc=subprocess.Popen(['install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy'], stdin=slave, stdout=out, stderr=out)
    try:
        start=time.monotonic()
        step=0
        for_key=0
        while time.monotonic()-start < 18:
            if proc.poll() is not None:
                raise RuntimeError('node exited early')
            elapsed=time.monotonic()-start
            if elapsed>for_key and len(node.frames)>20:
                send_key('z' if elapsed < 3 else 'c')
                for_key=elapsed+0.35
            step+=1
            node._apply_joint_torque()
            sim.mujoco.mj_step(node.model,node.data)
            node.timestamp=step*sim.DT
            if step%5==0:
                node._publish_robot_state(step)
            rclpy.spin_once(node,timeout_sec=0.0)
            if len(node.frames)>20 and all(np.allclose(p,target) and np.allclose(d,deriv) for p,d in node.frames[-20:]):
                break
            delay=start+step*sim.DT-time.monotonic()
            if delay>0: time.sleep(delay)
        assert np.isfinite(node.data.qpos).all()
        assert all(np.allclose(p,target) and np.allclose(d,deriv) for p,d in node.frames[-20:]) and len(node.frames)>=20
        ramp=[p[0] for p,d in node.frames if np.allclose(d,deriv*1.5) and np.allclose(p[3::4],0)]
        assert len(ramp)>100 and min(ramp)<target[0]*.3 and max(ramp)>target[0]*.9
        active_stop = '--active-stop' in sys.argv
        if not active_stop:
            send_key('x')
            deadline=time.monotonic()+2
            while 'rl_control ------------> liedown' not in log.read_text(errors='replace') and time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=0.01)
            assert 'rl_control ------------> liedown' in log.read_text(errors='replace')
        proc.terminate()
        # UDP receive and heartbeat may take five and two seconds to finish.
        status = proc.wait(timeout=10 if gamepad is not None else 4)
        print('SIGTERM during', 'RL control' if active_stop else 'lie-down', 'exit', status)
        assert status == 0
        print('PASS installed node + simulated ROS loopback',len(node.frames),'commands,',len(ramp),'ramp, 20 steady, kp/kd',target[0],deriv[0])
    finally:
        proc.terminate()
        try: proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        os.close(master)
        os.close(slave)
        if gamepad is not None:
            gamepad.close()
        node.destroy_node()
        rclpy.shutdown()
