import numpy as np
import matplotlib.pyplot as plt

class Robot:
    def __init__(self):
        """Initialize motion planner with robot controller"""
        self.dof = 7

        # Example DH parameters for Franka Emika 7-DOF robot
        # TODO: Fill in with actual DH parameters copy from milestone 1
        self.dh_parameters = np.array([[0, 0, 0.333, 0],
                                       [0, -np.pi/2, 0, 0],
                                       [0, np.pi/2, 0.316, 0],
                                       [0.0825, np.pi/2, 0, 0],
                                       [-0.0825, -np.pi/2, 0.384, 0],
                                       [0, np.pi/2, 0, 0],
                                       [0.088, np.pi/2, 0.2104, -np.pi/4]])  # Fill in with actual DH parameters

        # for acceleration, deceleration phases
        #TODO: You may adjust these parameters as needed
        self.total_time = 2.0  # total time for the trajectory
        self.accel_time = 0.5  # seconds
        self.decel_time = 0.5  # seconds
    
    def forward_kinematics(self, dh_parameters, thetas):
        """
        Compute forward kinematics
        
        Your implementation should:
        1. Compute transformation matrices for each frame using DH parameters
        2. Compute end-effector pose
        """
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

    # ------------------------------------------------------------------------------------------
    # STUDENT EXTENSION: Linear Interpolation Trajectory (Lerp) and Trapezoidal Velocity Profile
    # ----------------------------------------------------------------------------------------
    def compute_joint_trajectory(self, q0, q1, num_steps):
        """
        Compute an interpolation-based joint-space trajectory between q0 and q1.

        Your implementation should:
        1. Interpolate between q0 and q1 to generate intermediate waypoints
        2. apply to achieve trapezoidal velocity or other smooth motion profiles

        Parameters
        ----------
        q0, q1 : np.ndarray
            Start and goal joint configurations (7x1 each)
        num_steps : int
            Number of waypoints to generate
        
        Returns
        -------
        np.ndarray
            Trajectory as an array of shape (N, 7) containing interpolated
            joint angles, where N is the number of waypoints.
        
        Notes
        -----
        - You may choose:
            * total_time (e.g., 2.0 s)
            * number of waypoints (e.g., 20)
            * acceleration and deceleration durations (e.g., 0.5 s each)
        - Start simple: use linear interpolation (LERP).
        - Then extend it with trapezoidal.
        """
        q0, q1 = np.array(q0), np.array(q1)
        if q0.shape[0] != self.dof or q1.shape[0] != self.dof:
            raise ValueError(f"Expecting joint vectors of length {self.dof}")

        # ---------------- BEGIN STUDENT SECTION ----------------
        # TODO: Implement interpolation here
        # 
        # You are welcome to try any other interpolation methods as well. 
        # Below is just a simple example to get you started.

        # -------------------------------------------------------
        # Example (simple linear interpolation):
        # N = 20
        # t = np.linspace(0, 1, N)
        # traj = np.outer(t, q1 - q0) + q0
        #
        # To make smoother motion, implement trapezoidal velocity profile:
        T =  self.total_time
        accel_time = self.accel_time
        decel_time = self.decel_time
        cruise_time = T - (accel_time + decel_time)
        N = num_steps
        dt = T / (N - 1)
        traj = []
        for i in range(N):
            current_time = i * dt
            if current_time < accel_time:
                # Acceleration phase
                a = (q1 - q0) / (T - decel_time)
                q_t = q0 + 0.5 * a * (current_time ** 2) / accel_time
            elif current_time < (accel_time + cruise_time):
                # Constant velocity phase
                a = (q1 - q0) / (T - decel_time)
                q_t = q0 + a * (current_time - (accel_time / 2))
            else:
                # Deceleration phase
                a = (q1 - q0) / (T - decel_time)
                t_dec = current_time - (accel_time + cruise_time)
                q_t = q1 - 0.5 * a * ((decel_time - t_dec) ** 2) / decel_time
            traj.append(q_t)

        return np.array(traj)
        #
        #
        # return traj
        # -------------------------------------------------------


    def plot_end_effector_trajectory(self, traj):
        """
        Plot the end-effector trajectory for a given joint-space trajectory
        using the robot's DH parameters stored in self.dh_parameters.
        
        Parameters
        ----------
        traj : np.ndarray
            Array of joint configurations, shape (N, 7)
        """

        ee_positions = []

        #TODO: Compute end-effector positions along the trajectory
        for q in traj:
            ee_pose = self.forward_kinematics(self.dh_parameters, q) # Compute FK using self.forward_kinematics
            ee_positions.append(ee_pose[:3, 3])  # Extract XYZ position

        ee_positions = np.array(ee_positions)

        fig = plt.figure()
        ax = fig.add_subplot(111, projection='3d')
        ax.plot(ee_positions[:, 0], ee_positions[:, 1], ee_positions[:, 2], marker='o')
        ax.set_xlabel('X [m]')
        ax.set_ylabel('Y [m]')
        ax.set_zlabel('Z [m]')
        ax.set_title('End-Effector Trajectory')
        plt.savefig('end_effector_trajectory.png')
        plt.show()



    # ---------------------------------------------------------------
    # TODO: Compute the Jacobian analytically
    # ---------------------------------------------------------------
    def compute_jacobian_analytical(self, thetas):
        """
        Compute the analytical Jacobian for the given joint configuration.

        Parameters
        ----------
        thetas : np.ndarray
            Joint configuration (7,)

        Returns
        -------
        J : np.ndarray
            6x7 Jacobian matrix [linear; angular]
        """
        if thetas.ndim != 1:
            raise ValueError("Expecting a 1D array of joint angles.")
        if thetas.shape[0] != self.dof:
            raise ValueError(f"Expected {self.dof} joint angles, got {thetas.shape[0]}")

        # ---------------- BEGIN STUDENT SECTION ----------------
        # TODO: Implement the analytical Jacobian computation using modified DH parameter convention
        #
        # Example:
        # J = np.zeros((6, self.dof))
        # for i in range(self.dof):
        #     ...
        # return J
        J = np.zeros((6, self.dof))

        T_ee = self.forward_kinematics(self.dh_parameters, thetas)
        o_ee = T_ee[:3, 3] 
        
        for i in range(self.dof):
            T_i = self.forward_kinematics(self.dh_parameters[:i+1], thetas[:i+1])
            z_i = T_i[:3, 2] 
            o_i = T_i[:3, 3] 

            Jp = np.cross(z_i, (o_ee - o_i)) 
            Jo = z_i

            J[0:3, i] = Jp
            J[3:6, i] = Jo
        return J
        # --------------------------------------------------------

    # ---------------------------------------------------------------
    # TODO: Compute the Jacobian numerically
    # ---------------------------------------------------------------
    def compute_jacobian_numerical(self, thetas, delta=1e-4):
        """
        Compute the numerical Jacobian by finite differences.

        Parameters
        ----------
        thetas : np.ndarray
            Joint configuration (7,)
        delta : float
            Small change for numerical differentiation

        Returns
        -------
        J : np.ndarray
            6x7 Jacobian matrix [linear; angular]
        """
        if thetas.ndim != 1:
            raise ValueError("Expecting a 1D array of joint angles.")
        if thetas.shape[0] != self.dof:
            raise ValueError(f"Expected {self.dof} joint angles, got {thetas.shape[0]}")

        # Compute base pose
        T0 = self.forward_kinematics(self.dh_parameters, thetas) # Compute FK using self.forward_kinematics
        pos0 = T0[:3, 3]
        R0 = T0[:3, :3]

        J = np.zeros((6, self.dof))

        # ---------------- BEGIN STUDENT SECTION ----------------
        # TODO: Implement numerical differentiation
        # For each joint i:
        #   perturb theta_i by +delta
        #   compute new FK
        #   compute difference in position and orientation
        #   fill J columns as (Δx/δ, Δθ/δ)
        #
        # Hint: To get Δθ, use rotation difference:
        #       R_err = R0.T @ R1
        #       rot_vec = np.arctan2(..., ...)   # or convert to axis-angle
        #
        # Return the concatenated Jacobian.
        for i in range(self.dof):
            thetas_perturbed = np.copy(thetas)
            thetas_perturbed[i] += delta

            T1 = self.forward_kinematics(self.dh_parameters, thetas_perturbed)
            pos1 = T1[:3, 3]
            R1 = T1[:3, :3]

            # Linear part
            Jp = (pos1 - pos0) / delta

            # Angular part (converted to axis-angle)
            R_err = R0.T @ R1
            
            phi_x_eff = R_err[2, 1] - R_err[1, 2]
            phi_y_eff = R_err[0, 2] - R_err[2, 0]
            phi_z_eff = R_err[1, 0] - R_err[0, 1]
            
            phi_eff = 0.5 * np.array([phi_x_eff, phi_y_eff, phi_z_eff])
            
            rot_vec = R0 @ phi_eff
            Jo = rot_vec / delta
            J[0:3, i] = Jp
            J[3:6, i] = Jo
            
        return J
        # --------------------------------------------------------
