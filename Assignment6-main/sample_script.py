import argparse
import sys
import time
from frankapy import FrankaArm
from frankapy import FrankaConstants as FC

def wait_for_enter():
    if sys.version_info[0] < 3:
        raw_input('Press Enter to continue:')
    else:
        input('Press Enter to continue:')

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--time', '-t', type=float, default=10)
    parser.add_argument('--open_gripper', '-o', action='store_true')
    args = parser.parse_args()

    print('Starting robot')
    fa = FrankaArm()
    if args.open_gripper:
        fa.open_gripper()

    print('Be very careful!! Make sure the robot can safely move to HOME JOINTS Position.')
    wait_for_enter()

    # need to fill in values here
    q_home = [1.24040727e-04, -7.85814098e-01, -1.68973921e-04, -2.35758946e+00, 3.96041213e-04, 1.57110939e+00, 7.85075932e-01]
    q_pre_pick = [0.09994877, 0.24572479, 0.20938461, -2.14673868, -0.17021223, 2.42739688, 1.13037256]
    q_pick = [0.07236545, 0.56528274, 0.21176408, -2.07111853, -0.163015, 2.62074941, 1.16397695]
    q_drop = [-0.21225413, 0.47676318, 0.04297151, -2.14607436, -0.07724039, 2.64349629, 0.61692125]

    def move_joints(target):
        fa.goto_joints(target, use_impedance=False, dynamic=False)
        time.sleep(0.5)

    try:
        fa.reset_joints()

        # move to pick up jenga block
        move_joints(q_home)
        move_joints(q_pre_pick)
        move_joints(q_pick)
        # close gripper to pick up block
        fa.close_gripper()

        # move to drop block
        move_joints(q_pre_pick)
        move_joints(q_drop)
        # open gripper to drop block
        fa.open_gripper()

        # return to home
        move_joints(q_pre_pick)
        move_joints(q_home)
    except Exception as e:
        print('An error occurred: {}'.format(e))
    finally:
        print('Resetting robot to a safe position')