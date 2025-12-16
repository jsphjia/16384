import os, time, pickle as pkl, numpy as np
from pathlib import Path
from frankapy_or_sim import get_franka, is_sim

def calculate_jacobian_RR(fa, L1=0.316, L2=0.384+0.088):
    """
    Calculate the 2×2 Jacobian for a planar RR arm (using joints 2 and 4).
    See handout for details.
    """
    joints = fa.get_joints()
    theta1 = -joints[1]
    theta2 =  joints[3]

    J_reduced = np.zeros((2, 2))
    # TODO: fill these four lines, per the handout
    J_reduced[0, 0] = -1 * L1 * np.sin(theta1) - L2 * np.sin(theta1 + theta2)
    J_reduced[0, 1] = -1 * L2 * np.sin(theta1 + theta2)
    J_reduced[1, 0] = L1 * np.cos(theta1) + L2 * np.cos(theta1 + theta2)
    J_reduced[1, 1] =  L2 * np.cos(theta1 + theta2)

    return J_reduced


def _load_pose_traj(traj_path: Path):
    try:
        from autolab_core import RigidTransform
    except Exception:
        RigidTransform = None
    poses = pkl.load(open(traj_path, "rb"))
    out = []
    for p in poses:
        if RigidTransform is not None and isinstance(p, RigidTransform):
            out.append((np.asarray(p.translation), np.asarray(p.quaternion)))
        elif isinstance(p, dict) and "translation" in p and "quaternion" in p:
            out.append((np.asarray(p["translation"]), np.asarray(p["quaternion"])))
        elif isinstance(p, (tuple, list)) and len(p) == 2:
            out.append((np.asarray(p[0]), np.asarray(p[1])))
        else:
            raise TypeError("Unsupported pose format in franka_traj.pkl")
    return out


def _resolved_rate_step(robot, p_des, dt, kp=2.0):
    J = robot.get_jacobian()[:3, :]               
    p_cur = robot.get_end_effector_pose()[:3, 3]
    v = kp * (p_des - p_cur)

    cols = [1, 3]             # only joints 2 & 4 (0-indexed)
    Jsub = J[:, cols]         # 3x2
    lam = 1e-4
    dqsub = Jsub.T @ np.linalg.solve(Jsub @ Jsub.T + lam*np.eye(3), v)

    q = robot.get_joints()
    dq = np.zeros_like(q)
    dq[cols] = dqsub          # only move j2 & j4
    robot.reset(q=q + dq * dt)
    robot.step()
    return robot.get_joints()


def _follow_traj_sim(fa, traj, T=10.0, dt=0.01):
    ts = np.arange(0, T, dt)
    for i, _t in enumerate(ts):
        if i < len(traj):
            p_des, _ = traj[i]
            _resolved_rate_step(fa, p_des, dt)
        else:
            fa.step()


def _follow_traj_hardware(fa, traj, T=10.0, dt=0.01):
    """Original frankapy/ROS publisher path kept intact for the robot."""
    import rospy
    from autolab_core import RigidTransform
    from frankapy import FrankaConstants as FC
    from franka_interface_msgs.msg import SensorDataGroup
    from frankapy import SensorDataMessageType
    from frankapy.proto_utils import sensor_proto2ros_msg, make_sensor_group_msg
    from frankapy.proto import PosePositionSensorMessage, ShouldTerminateSensorMessage

    ts = np.arange(0, T, dt)
    pub = rospy.Publisher(FC.DEFAULT_SENSOR_PUBLISHER_TOPIC, SensorDataGroup, queue_size=10)
    rate = rospy.Rate(1 / dt)

    fa.goto_pose(RigidTransform(translation=traj[1][0], rotation=np.eye(3)),
                 duration=T, dynamic=True, buffer_time=10,
                 cartesian_impedances=[600.0, 600.0, 600.0, 50.0, 50.0, 50.0])

    init_time = rospy.Time.now().to_time()
    for i in range(2, len(ts)):
        timestamp = rospy.Time.now().to_time() - init_time
        position, quat = traj[i]
        msg = PosePositionSensorMessage(id=i, timestamp=timestamp,
                                        position=position, quaternion=quat)
        ros_msg = make_sensor_group_msg(
            trajectory_generator_sensor_msg=sensor_proto2ros_msg(
                msg, SensorDataMessageType.POSE_POSITION)
        )
        pub.publish(ros_msg)
        rate.sleep()

    term = ShouldTerminateSensorMessage(
        timestamp=rospy.Time.now().to_time() - init_time, should_terminate=True)
    ros_msg = make_sensor_group_msg(
        termination_handler_sensor_msg=sensor_proto2ros_msg(
            term, SensorDataMessageType.SHOULD_TERMINATE)
    )
    pub.publish(ros_msg)


def main():
    # Paths relative to this file (hands_on/)
    here = Path(__file__).resolve().parent
    traj_path = here / "franka_traj.pkl"

    # Bring up sim or hardware
    fa = get_franka(viewer=True)

    # Initial joints (same as hardware script)
    init_joints = np.array([0.0, -0.1, 0.0, -2.1, -np.pi/2, np.pi/2, 0.0])
    if is_sim():
        fa.reset(q=init_joints)     # sim "goto"
    else:
        print("Moving to initial position")
        fa.goto_joints(init_joints) # hardware goto
        print("At initial position")

    # Load trajectory
    traj = _load_pose_traj(traj_path)

    # Follow trajectory
    T, dt = 10.0, 0.01
    if is_sim():
        _follow_traj_sim(fa, traj, T=T, dt=dt)
    else:
        _follow_traj_hardware(fa, traj, T=T, dt=dt)

    # Compare Jacobians and save differences
    steps = int(T / dt)
    diffs, J_calc_list, J_api_list = [], [], []
    for _ in range(steps):
        J_calc = calculate_jacobian_RR(fa)  # 2x2 (student)
        if is_sim():
            J_full = fa.get_jacobian()
        else:
            q = fa.get_joints()
            J_full = fa.get_jacobian(q)
        J_api = J_full[:2, [1, 3]]
        diffs.append(np.linalg.norm(J_calc - J_api))
        J_calc_list.append(J_calc)
        J_api_list.append(J_api)
        if is_sim():
            fa.step()
        else:
            time.sleep(dt)

    np.save(here / "jacobian_differences.npy", np.asarray(diffs))
    print("Jacobians and differences saved to hands_on/jacobian_differences.npy")
    print(f"Average difference: {np.mean(diffs):.6f}")
    print(f"Max difference    : {np.max(diffs):.6f}")


if __name__ == "__main__":
    main()
