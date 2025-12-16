import sys
sys.path.append('../config')
import numpy as np

class Robot:
    def __init__(self):
        """Initialize motion planner with robot controller"""
        self.dof = 7
    
    def forward_kinematics(self, dh_parameters, thetas):
        """
        Compute foward kinematics
        
        Your implementation should:
        1. Compute transformation matrices for each frame using DH parameters
        2. Compute end-effector pose
        
        Parameters
        ----------
        dh_parameters: np.ndarray
            DH parameters (you can choose to apply the offset to the tool flange, center of gripper, or the pen tip)
        thetas : np.ndarray
            All joint angles
            
        Returns
        -------
        np.ndarray
            End-effector pose
        """
        if thetas.ndim != 1:
            raise ValueError('Expecting a 1D array of joint angles.')

        if thetas.shape[0] != self.dof:
            raise ValueError(f'Invalid number of joints: {thetas.shape[0]} found, expecting {self.dof}')
        
        # --------------- BEGIN STUDENT SECTION ------------------------------------------------
        # TODO
        dh = np.array([
                [0, 0, 0.333, 0],
                [0, -np.pi/2, 0, 0],
                [0, np.pi/2, 0.316, 0],
                [0.0825, np.pi/2, 0, 0],
                [-0.0825, -np.pi/2, 0.384, 0],
                [0, np.pi/2, 0, 0],
                [0.088, np.pi/2, 0.2104, -np.pi/4]
                ])
        frames = np.zeros((4, 4, len(dh) + 1))
        frames[:, :, 0] = np.eye(4)
        for i in range(len(dh)):
            a, alpha, d, theta_offset = dh[i]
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
    #         # --------------- END STUDENT SECTION --------------------------------------------------
    
    
# if __name__ == "__main__":
#     # Example usage
#     robot = Robot()
#     joints_1 = np.array([-2.53671011e-04, -7.85524150e-01, 2.69650713e-04, 1.57149069, 1.93432951e-04, -2.37059761, 7.85144727e-01])
#     joints_2 = np.array([-1.56268922e-04, -7.85586464e-01, 3.24314075e-04, 1.57065621e+00, 1.65917769e-04, -2.37900638e+00, 7.85161999e-01])
#     ee_pose = robot.forward_kinematics(np.array([]), joints_1)
#     ee_pose_2 = robot.forward_kinematics(np.array([]), joints_2)
#     print("Joints for Position 1:\n", joints_1)
#     print()
#     print("End-Effector Pose for Position 1:\n", ee_pose)
#     print()
#     print()
#     print("Joints for Position 2:\n", joints_2)
#     print()
#     print("End-Effector Pose for Position 2:\n", ee_pose_2)