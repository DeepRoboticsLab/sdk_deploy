"""Exercise the actual C++ policy on the SDK's MuJoCo model without ROS or motors."""
import ctypes as ct
import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
XML = ROOT / "S10_description/s10_mjcf/mjcf/S10.xml"
WEIGHTS = bytes(ROOT / "policy/policy.onnx")
ARRAY = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
HOME = [.05, -.35, .65, 0, -.05, -.35, .65, 0,
        .05, .35, -.65, 0, -.05, .35, -.65, 0]


def load(name):
    lib = ct.CDLL(str(Path(sys.argv[1]).resolve() / f"{name}.so"))
    lib.start_episode.argtypes = [ct.c_char_p]
    lib.start_episode.restype = None
    lib.step_policy.argtypes = [ARRAY, ARRAY, ARRAY]
    lib.step_policy.restype = None
    return lib


def episode(model, policy, command, seconds=10):
    d = mj.MjData(model)
    d.qpos[:3] = [0, 0, .43]
    d.qpos[7:] = HOME
    mj.mj_forward(model, d)
    policy.start_episode(WEIGHTS)
    cmd = np.array(command, dtype=float)
    idle = np.zeros(3)
    act = np.zeros((4, 16))
    heat = np.zeros(16)
    duration = seconds * 50
    poses, tilt_rate = [], []
    for i in range(-200, duration + 100):
        rot = d.xmat[model.body("base_link").id]
        poses.append([*d.qpos[:3], math.atan2(rot[3], rot[0])])
        moving = 0 <= i < duration
        if moving:
            tilt_rate.append(d.qvel[3:5].copy())
        # MuJoCo's base angular velocity is body-local. The two DDS
        # conversions of joint directions and offsets cancel in simulation.
        state = np.r_[d.qvel[3:6], rot, d.qpos[7:], d.qvel[6:]]
        policy.step_policy(state, cmd if moving else idle, act)
        kp, kd, pos, vel = act
        for _ in range(20):
            d.ctrl[:] = kp * (pos - d.qpos[7:]) + kd * (vel - d.qvel[6:])
            mj.mj_step(model, d)
            if moving:
                heat += np.square(d.qfrc_actuator[6:])
    p = np.array(poses)[200:]
    assert np.isfinite(p).all() and p[:, 2].min() > .25, "fall or unstable simulation"
    result = (p[duration] - p[0])[[0, 1, 3]]
    load = heat / (duration * 20)
    return np.r_[result, p[:, 2].min(), np.sqrt(np.mean(np.square(tilt_rate))),
                 load.mean(), load.max(), np.linalg.norm(p[-1, :2] - p[duration, :2])]


def main():
    stock, assisted = load("stock"), load("assisted")
    flat = mj.MjModel.from_xml_path(str(XML))
    spec = mj.MjSpec.from_file(str(XML))
    spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_BOX, pos=[1., 0., .025],
                            size=[.12, 1., .025], friction=[1., .01, .01])
    obstacle = spec.compile()
    flat.opt.timestep = obstacle.opt.timestep = .001
    print("test,mode,dx,dy,dyaw,min_z,tilt_rate_rms,mean_tau2,max_joint_tau2,stop_xy")
    for label, cmd, axis in [
        ("rest", [0, 0, 0], None), ("step", [.4, 0, 0], None),
        ("mixed", [.2, .15, .15], None),
        ("x", [.05/1.5, 0, 0], 0), ("y", [0, .05/.5, 0], 1),
        ("yaw", [0, 0, .05/.6], 2),
        ("raw_x", [.05, 0, 0], 0), ("raw_y", [0, .05, 0], 1),
        ("raw_yaw", [0, 0, .05], 2),
    ]:
        model = obstacle if label == "step" else flat
        results = []
        for name, policy in [("stock", stock), ("assisted", assisted)]:
            row = episode(model, policy, cmd)
            print(label, name, *(f"{x:.6f}" for x in row), sep=",", flush=True)
            results.append(row)
        before, after = results
        if axis is None:
            np.testing.assert_allclose(before, after, atol=1e-8, rtol=0)
            if label == "step":
                assert after[0] > 1.6
        else:
            assert after[axis] > max(.2, before[axis])

    if "--extended" in sys.argv:
        for friction, seconds in [(1., 30), (.9, 10), (1.1, 10)]:
            model = mj.MjModel.from_xml_path(str(XML))
            model.opt.timestep = .001
            model.geom_friction[:, 0] *= friction
            for axis, cmd in enumerate(np.diag([.05/1.5, .05/.5, .05/.6])):
                label = f"axis{axis}_{friction}mu_{seconds}s"
                for name, policy in [("stock", stock), ("assisted", assisted)]:
                    row = episode(model, policy, cmd, seconds)
                    print(label, name, *(f"{x:.6f}" for x in row), sep=",", flush=True)
                    if name == "assisted":
                        assert row[axis] > 0


if __name__ == "__main__":
    main()
