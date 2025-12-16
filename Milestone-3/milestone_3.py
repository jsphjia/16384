import numpy as np
import matplotlib.pyplot as plt

# Utility functions for quaternion and rotation matrix conversions
def rotation_to_quaternion(R):
    """Convert 3x3 rotation matrix to quaternion [x,y,z,w]. DO NOT MODIFY."""
    tr = np.trace(R)
    if tr > 0:
        S = np.sqrt(tr + 1.0) * 2
        w = 0.25 * S
        x = (R[2,1] - R[1,2]) / S
        y = (R[0,2] - R[2,0]) / S
        z = (R[1,0] - R[0,1]) / S
    else:
        if R[0,0] > R[1,1] and R[0,0] > R[2,2]:
            S = np.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2
            w = (R[2,1] - R[1,2]) / S
            x = 0.25 * S
            y = (R[0,1] + R[1,0]) / S
            z = (R[0,2] + R[2,0]) / S
        elif R[1,1] > R[2,2]:
            S = np.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2
            w = (R[0,2] - R[2,0]) / S
            x = (R[0,1] + R[1,0]) / S
            y = 0.25 * S
            z = (R[1,2] + R[2,1]) / S
        else:
            S = np.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2
            w = (R[1,0] - R[0,1]) / S
            x = (R[0,2] + R[2,0]) / S
            y = (R[1,2] + R[2,1]) / S
            z = 0.25 * S
    return np.array([x, y, z, w])


def quaternion_to_rotation(q):
    """Convert quaternion [x,y,z,w] to rotation matrix. DO NOT MODIFY."""
    x, y, z, w = q
    return np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - z*w),       2*(x*z + y*w)],
        [2*(x*y + z*w),         1 - 2*(x*x + z*z),   2*(y*z - x*w)],
        [2*(x*z - y*w),         2*(y*z + x*w),       1 - 2*(x*x + y*y)]
    ])


class Robot:
    def __init__(self):
        """Initialize motion planner with robot controller"""
        self.dof = 7

        # DH parameters for Franka Emika 7-DOF robot (Modified DH)
        # [a, alpha, d, theta_offset]
        self.dh_parameters = np.array([
            [0,      0,       0.333,  0],
            [0,      -np.pi/2, 0,      0],
            [0,      np.pi/2,  0.316,  0],
            [0.0825, np.pi/2,  0,      0],
            [-0.0825, -np.pi/2, 0.384,  0],
            [0,      np.pi/2,  0,      0],
            [0.088,  np.pi/2,  0.2104, -np.pi/4] # Standard + Tool offset
        ])

        self.total_time = 2.0
        self.accel_time = 0.5
        self.decel_time = 0.5

        # Joint limits
        self.JOINT_LIMITS_MIN = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
        self.JOINT_LIMITS_MAX = np.array([ 2.8973,  1.7628,  2.8973, -0.0698,  2.8973,  3.7525,  2.8973])

    def forward_kinematics(self, dh_parameters, thetas):
        """Compute forward kinematics (Modified DH)"""
        if thetas.ndim != 1:
            raise ValueError('Expecting a 1D array of joint angles.')
        # if thetas.shape[0] != self.dof:
        #     raise ValueError(f'Invalid number of joints: {thetas.shape[0]} found, expecting {self.dof}')
        
        frames = np.zeros((4, 4, len(dh_parameters) + 1))
        frames[:, :, 0] = np.eye(4)
        for i in range(len(dh_parameters)):
            a, alpha, d, theta_offset = dh_parameters[i]
            theta = thetas[i] + theta_offset

            ct, st = np.cos(theta), np.sin(theta)
            ca, sa = np.cos(alpha), np.sin(alpha)

            rot_x = np.array([
                [1, 0, 0, 0],
                [0, ca, -sa, 0],
                [0, sa, ca, 0],
                [0, 0, 0, 1]
            ])

            trans_x = np.array([
                [1, 0, 0, a],
                [0, 1, 0, 0],
                [0, 0, 1, 0],
                [0, 0, 0, 1]
            ])

            rot_z = np.array([
                [ct, -st, 0, 0],
                [st, ct, 0, 0],
                [0, 0, 1, 0],
                [0, 0, 0, 1]
            ])

            trans_z = np.array([
                [1, 0, 0, 0],
                [0, 1, 0, 0],
                [0, 0, 1, d],
                [0, 0, 0, 1]
            ])

            T_i =  trans_x @ rot_x @ rot_z @ trans_z
            frames[:, :, i + 1] = frames[:, :, i] @ T_i

        return frames[:, :, -1]

    def compute_joint_trajectory(self, q0, q1, num_steps):
        """Trapezoidal velocity profile interpolation"""
        q0, q1 = np.array(q0), np.array(q1)
        T = self.total_time
        accel_time = self.accel_time
        decel_time = self.decel_time
        cruise_time = T - (accel_time + decel_time)
        dt = T / (num_steps - 1)
        
        traj = []
        for i in range(num_steps):
            t_curr = i * dt
            if t_curr < accel_time:
                # Acceleration
                s = 0.5 * (t_curr ** 2) / (accel_time * (T - decel_time))
            elif t_curr < (accel_time + cruise_time):
                # Constant velocity
                s_acc = 0.5 * accel_time / (T - decel_time)
                v_const = 1.0 / (T - decel_time)
                s = s_acc + v_const * (t_curr - accel_time)
            else:
                # Deceleration
                t_dec = t_curr - (accel_time + cruise_time)
                t_remain = T - t_curr
                s = 1.0 - 0.5 * (t_remain ** 2) / (decel_time * (T - decel_time))
                
            q_t = q0 + s * (q1 - q0)
            traj.append(q_t)

        return np.array(traj)

    def plot_end_effector_trajectory(self, traj):
        ee_positions = []
        for q in traj:
            ee_pose = self.forward_kinematics(self.dh_parameters, q)
            ee_positions.append(ee_pose[:3, 3])
        ee_positions = np.array(ee_positions)
        fig = plt.figure()
        ax = fig.add_subplot(111, projection='3d')
        ax.plot(ee_positions[:, 0], ee_positions[:, 1], ee_positions[:, 2], marker='o')
        plt.show()

    def plot_joint_pos_and_vel(self, traj, T=4.0):
        # Implementation assumed from template
        pass 

    def compute_jacobian_analytical(self, thetas):
        """Analytical Jacobian for Modified DH parameters."""
        J = np.zeros((6, self.dof))
        T_ee = self.forward_kinematics(self.dh_parameters, thetas)
        o_ee = T_ee[:3, 3]

        T_curr = np.eye(4)
        for i in range(self.dof):
            a, alpha, d, theta_offset = self.dh_parameters[i]
            
            # 1. Apply Link Transform to find axis origin and vector
            ca, sa = np.cos(alpha), np.sin(alpha)
            T_link = np.array([
                [1, 0, 0, a],
                [0, ca, -sa, 0],
                [0, sa, ca, 0],
                [0, 0, 0, 1]
            ])
            T_frame_axis = T_curr @ T_link
            
            z_i = T_frame_axis[:3, 2]
            o_i = T_frame_axis[:3, 3]
            
            J[:3, i] = np.cross(z_i, o_ee - o_i)
            J[3:, i] = z_i
            
            # 2. Update T_curr with Joint Transform
            theta = thetas[i] + theta_offset
            ct, st = np.cos(theta), np.sin(theta)
            T_joint = np.array([
                [ct, -st, 0, 0],
                [st, ct, 0, 0],
                [0, 0, 1, d],
                [0, 0, 0, 1]
            ])
            T_curr = T_frame_axis @ T_joint
            
        return J

    def compute_jacobian_numerical(self, thetas, delta=1e-4):
        """Numerical Jacobian using Finite Differences."""
        J = np.zeros((6, self.dof))
        T0 = self.forward_kinematics(self.dh_parameters, thetas)
        pos0 = T0[:3, 3]
        R0 = T0[:3, :3]

        for i in range(self.dof):
            q_pert = thetas.copy()
            q_pert[i] += delta
            T1 = self.forward_kinematics(self.dh_parameters, q_pert)
            pos1 = T1[:3, 3]
            R1 = T1[:3, :3]

            J[:3, i] = (pos1 - pos0) / delta

            R_rel = R0.T @ R1
            ax_x = R_rel[2, 1] - R_rel[1, 2]
            ax_y = R_rel[0, 2] - R_rel[2, 0]
            ax_z = R_rel[1, 0] - R_rel[0, 1]
            phi_body = 0.5 * np.array([ax_x, ax_y, ax_z])
            
            phi_base = R0 @ phi_body
            J[3:, i] = phi_base / delta
            
        return J

    def inverse_kinematics_numerical(self, q_init, T_target, step_size=0.1, max_iters=2000, eps_pos=1e-4, eps_rot=1e-3):
        q = q_init.copy()
        
        for _ in range(max_iters):
            T_curr = self.forward_kinematics(self.dh_parameters, q)
            R_curr = T_curr[:3, :3]
            p_curr = T_curr[:3, 3]
            p_target = T_target[:3, 3]
            R_target = T_target[:3, :3]
            
            pos_error = p_target - p_curr
            R_err = R_curr.T @ R_target
            
            tr = np.trace(R_err)
            arg = (tr - 1) / 2.0
            arg = np.clip(arg, -1.0, 1.0)
            angle = np.arccos(arg)
            
            axis = np.array([
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1]
            ])
            sin_angle_2 = np.linalg.norm(axis)
            
            if sin_angle_2 < 1e-6:
                rot_vec_body = np.zeros(3)
            else:
                unit_axis = axis / sin_angle_2
                rot_vec_body = angle * unit_axis
                
            rot_vec_base = R_curr @ rot_vec_body
            
            if np.linalg.norm(pos_error) < eps_pos and np.linalg.norm(rot_vec_base) < eps_rot:
                break
                
            e = np.concatenate((pos_error, rot_vec_base))
            J = self.compute_jacobian_numerical(q)
            gradient = J.T @ e  
            
            q += step_size * gradient
            q = np.clip(q, self.JOINT_LIMITS_MIN, self.JOINT_LIMITS_MAX)
            
        return q
    
    def draw_line(self, q_start, dp, num_steps=100):
        print("draw")
        T_start = self.forward_kinematics(self.dh_parameters, q_start)
        p_start = T_start[:3, 3]
        R_start = T_start[:3, :3]
        p_goal = p_start + dp
        
        traj = []
        q_prev = q_start.copy()
        
        for s in np.linspace(0, 1, num_steps):
            print(s)
            p_s = (1 - s) * p_start + s * p_goal
            T_s = np.eye(4)
            T_s[:3, :3] = R_start
            T_s[:3, 3] = p_s
            
            q_next = self.inverse_kinematics_numerical(q_prev, T_s,step_size = 0.085)
            traj.append(q_next)
            q_prev = q_next

        return np.array(traj)

    def draw_curve(self, q_start, curve_fn, num_steps=100):
        traj = []
        q_prev = q_start
        traj.append(q_prev)
        points = np.linspace(0.01, 1, num_steps)

        for s in points:
            T_s = curve_fn(s)
            print(s)
            print(T_s[:3, 3])
            q_next = self.inverse_kinematics_numerical(q_prev, T_s)
            print(q_next)
            traj.append(q_next)
            q_prev = q_next
        return np.array(traj)
    
    def slerp(self, q1: np.ndarray, q2: np.ndarray, s: float) -> np.ndarray:
        """
        Spherical linear interpolation (SLERP) between two quaternions.

        Parameters
        ----------
        q1, q2 : np.ndarray, shape (4,)
            Input quaternions in (x,y,z,w) format.
        s : float in [0,1]
            Interpolation parameter.

        Returns
        -------
        q_out : np.ndarray, shape (4,)
            Interpolated quaternion.
        """
        dot_product = np.dot(q1, q2)
        if dot_product < 0.0:
            q2 = -q2
            dot_product = -dot_product

        DOT_THRESHOLD = 0.9995
        if dot_product > DOT_THRESHOLD:
            q_out = (1 - s) * q1 + s * q2
            q_out /= np.linalg.norm(q_out)
            return q_out

        theta_0 = np.arccos(dot_product)
        sin_theta_0 = np.sin(theta_0)

        theta_s = theta_0 * s
        sin_theta_s = np.sin(theta_s)

        s1 = np.sin(theta_0 - theta_s) / sin_theta_0
        s2 = sin_theta_s / sin_theta_0

        q_out = s1 * q1 + s2 * q2
        return q_out

    def rotate_torch_trajectory(self,
                                q_start: np.ndarray,    # (7,)
                                R_goal: np.ndarray,     # (3,3)
                                num_steps: int = 20,
                                direction: str = "up") -> np.ndarray:
        """
        Compute a joint trajectory that rotates the torch/light
        while keeping its position fixed.

        Returns
        -------
        traj : np.ndarray, shape (num_steps, 7)
        """
        traj = []

        # get start end-effector pose
        T_start = self.forward_kinematics(self.dh_parameters, q_start)
        p_start = T_start[:3, 3]
        R_start = T_start[:3, :3]

        q_prev = q_start.copy()
        q_start_quat = rotation_to_quaternion(R_start)
        R_goal_quat = rotation_to_quaternion(R_goal)

        for s in np.linspace(0, 1, num_steps):
            q_interp_quat = self.slerp(q_start_quat, R_goal_quat, s)
            R_interp = quaternion_to_rotation(q_interp_quat)
            T_s = np.eye(4)
            T_s[:3, :3] = R_interp
            T_s[:3, 3] = p_start
            
            q_next = self.inverse_kinematics_numerical(q_prev, T_s)
            traj.append(q_next)
            q_prev = q_next
        return np.array(traj)
