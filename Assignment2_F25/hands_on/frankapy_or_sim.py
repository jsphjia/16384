import os
from pathlib import Path
import sys
import numpy as np

USE_SIM = os.getenv("USE_SIM", "0").lower() in ("1", "true", "yes", "y")

hw2_root = Path(__file__).resolve().parents[1]
if str(hw2_root) not in sys.path:
    sys.path.insert(0, str(hw2_root))

def is_sim():
    return USE_SIM

def get_franka(viewer=False):
    if not USE_SIM:
        from frankapy import FrankaArm
        return FrankaArm()

    from mujoco_franka_adapter import get_robot_interface

    model_xml = hw2_root / "franka_panda.xml"
    joint_names = (
        "panda0_joint1","panda0_joint2","panda0_joint3",
        "panda0_joint4","panda0_joint5","panda0_joint6","panda0_joint7",
    )
    ee_site = "end_effector"
    viewer = viewer or os.getenv("USE_SIM_VIEWER", "0").lower() in ("1","true","yes","y")
    init_joints = (0.0, -0.1, 0.0, -2.1, -np.pi/2, np.pi/2, 0.0)
    return get_robot_interface(
        use_sim=True,
        model_xml=str(model_xml),
        joint_names=joint_names,
        ee_site=ee_site,
        viewer=viewer,
        init_q=init_joints,
    )
