import numpy as np
from FrankaRobot16384 import Franka16384       # Robot wrapper
from milestone_3 import Robot                  # Student motion planner
import time

def wait_for_user(prompt="[Press 'n' for next, 'r' to retry, or 'q' to quit]: "):
    """Pause execution and wait for valid user input."""
    while True:
        user_input = input(prompt).strip().lower()
        if user_input in ['n', 'r', 'q']:
            return user_input
        print("Invalid input. Please press 'n', 'r', or 'q'.")

def test_slerp():
    franka = Franka16384()  
    planner = Robot()       

    franka.open_gripper()
    franka.reset()

    q_start = ... # initial joint angles
    R_goal = ...  # desired rotation matrix
    traj = planner.rotate_torch_trajectory(q_start, R_goal, num_steps=20)
    planner.plot_end_effector_trajectory(traj)
    franka.follow_trajectory(traj)

    franka.reset()

def main():
    test_slerp()

if __name__ == "__main__":
    main()