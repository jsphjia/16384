"""
MuJoCo drop-in adapter for the Franka arm used in 16384 Homework 2 ("Code Questions").

Goal
-----
Let students run the *exact same* scripts they would run on hardware, but
backed by a MuJoCo simulator. The adapter exposes a thin interface that mirrors
common Franka interfaces used in class (e.g., `get_joints`, `get_joint_velocities`,
`get_jacobian`, `set_torques` / `exec_torque_cmd`, etc.).

Usage
-----
1) Install MuJoCo (>=3.1) and Python package `mujoco`.

2) Obtain a Franka Panda MJCF (XML). Recommended sources:
   - The official MuJoCo model zoo's `franka_panda.xml`.
   - Any Panda MJCF your lab already uses.

3) In your assignment scripts, *instead of* importing the hardware interface,
   do:

   >>> from mujoco_franka_adapter import get_robot_interface
   >>> robot = get_robot_interface(
   ...     use_sim=True,                        # or set env: USE_SIM=1
   ...     model_xml="path/to/franka_panda.xml",
   ...     dt=0.002,                            # 500 Hz sim step (adjust as needed)
   ...     viewer=False                         # set True to open MuJoCo viewer
   ... )

   # Now call the same methods your hardware code expects:
   >>> q = robot.get_joints()
   >>> dq = robot.get_joint_velocities()
   >>> J = robot.get_jacobian()
   >>> robot.set_torques(np.zeros(7))          # gravity off; add your control law

4) When ready for hardware, switch back to your original import or call
   `get_robot_interface(use_sim=False)`.

Notes
-----
- This adapter tries hard to be API-compatible with typical class code.
  If your script calls `exec_torque_cmd`, `send_joint_torques`, or `set_torques`,
  all are supported and equivalent (aliases).
- End-effector pose and Jacobian are computed using MuJoCo's native functions.
- The adapter assumes 7-DoF Panda joints in order (j1..j7). If your MJCF uses
  different names, pass `joint_names=[...]`.
- If your assignment expects `get_end_effector_pose()` to return (R, p) or a 4x4
  transform, set `pose_as_matrix=True`.

"""
from __future__ import annotations
import os
import time
from dataclasses import dataclass
from typing import Iterable, Optional, Tuple

import numpy as np

try:
    import mujoco
    from mujoco import MjModel, MjData
    _HAVE_MJ = True
except Exception as e:
    _HAVE_MJ = False
    _MJ_IMPORT_ERR = e

try:
    from mujoco import viewer as mj_viewer
    _HAS_BUILTIN_VIEWER = True

except Exception as e:
    _HAS_BUILTIN_VIEWER = False
    _VIEWER_IMPORT_ERR = e

# ------------------------------- Utilities ---------------------------------

def _require_mj():
    if not _HAVE_MJ:
        raise RuntimeError(
            "The 'mujoco' package is required for simulation. Original error: %r" % _MJ_IMPORT_ERR
        )


def _to_np(x) -> np.ndarray:
    return np.asarray(x, dtype=float).copy()


# --------------------------- Franka MuJoCo Adapter ---------------------------

@dataclass
class SimConfig:
    model_xml: str
    dt: float = 0.002  # 500 Hz physics step
    viewer: bool = True
    joint_names: Tuple[str, ...] = (
        "panda0_joint1", "panda0_joint2", "panda0_joint3", "panda0_joint4",
        "panda0_joint5", "panda0_joint6", "panda0_joint7",
    )
    ee_site: str = "end_effector"  # change to match your MJCF
    pose_as_matrix: bool = True
    init_q: Optional[Tuple[float, ...]] = None


class FrankaSim:
    """Lightweight Franka (Panda) wrapper on top of MuJoCo.

    Methods aim to mirror common hardware API calls used in class code.
    """

    def __init__(self, cfg: SimConfig):
        _require_mj()
        if not os.path.exists(cfg.model_xml):
            raise FileNotFoundError(
                f"MuJoCo model XML not found: {cfg.model_xml}. Provide a valid Franka MJCF."
            )
        self.cfg = cfg
        self.model: MjModel = mujoco.MjModel.from_xml_path(cfg.model_xml)
        self.data: MjData = mujoco.MjData(self.model)

        # Simulation step size; can be different from model.opt.timestep
        self.dt = float(cfg.dt)
        self._last_step_t = time.time()

        # Joint indices
        self.jnt_ids = np.array([self.model.joint(name).id for name in cfg.joint_names], dtype=int)
        self.qaddr = np.array([self.model.jnt_qposadr[i] for i in self.jnt_ids], dtype=int)
        self.dqaddr = np.array([self.model.jnt_dofadr[i] for i in self.jnt_ids], dtype=int)

        # Actuator addresses (assume torque actuators mapped 1:1 to joints)
        self.actuator_ids = []
        for name in cfg.joint_names:
            try:
                self.actuator_ids.append(self.model.actuator(name).id)
            except KeyError:
                # Fallback: try actuator names like 'actuator_panda_joint1'
                try:
                    self.actuator_ids.append(self.model.actuator(f"actuator_{name}").id)
                except KeyError:
                    raise KeyError(
                        f"No actuator found for joint '{name}'. Ensure your MJCF defines a torque actuator with the same name."
                    )
        self.actuator_ids = np.array(self.actuator_ids, dtype=int)

        # EE site id (for pose/Jacobian)
        try:
            self.ee_site_id = self.model.site(self.cfg.ee_site).id
        except KeyError:
            # If not using a site, you can switch to a body name here
            raise KeyError(
                f"EE site '{self.cfg.ee_site}' not found. Update SimConfig.ee_site to match your MJCF."
            )

        # Reset to default qpos
        mujoco.mj_resetData(self.model, self.data)
        if cfg.init_q is not None:
            qaddr = [self.model.jnt_qposadr[self.model.joint(n).id] for n in cfg.joint_names]
            self.data.qpos[np.array(qaddr, int)] = np.asarray(cfg.init_q, float)
        mujoco.mj_forward(self.model, self.data)
        self.zero_torques()

        self._viewer = None
        if self.cfg.viewer:
            if _HAS_BUILTIN_VIEWER:
                try:
                    self._viewer = mj_viewer.launch_passive(self.model, self.data)
                except Exception as e:
                    print(f"[mujoco_franka_adapter] Built-in viewer failed; running headless. Reason: {e}")
                    self._viewer = None
            else:
                print(f"[mujoco_franka_adapter] Viewer submodule not importable; running headless. Reason: {_VIEWER_IMPORT_ERR}")



    # ----------------------------- State Accessors ----------------------------

    def get_joints(self) -> np.ndarray:
        """Return joint positions (7,)."""
        return self.data.qpos[self.qaddr].copy()

    def get_joint_positions(self) -> np.ndarray:
        return self.get_joints()

    def get_joint_velocities(self) -> np.ndarray:
        return self.data.qvel[self.dqaddr].copy()

    def get_end_effector_pose(self):
        """Return 4x4 homogeneous transform of the EE site by default."""
        xmat = self.data.site_xmat[self.ee_site_id].reshape(3, 3)
        xpos = self.data.site_xpos[self.ee_site_id].copy()
        if self.cfg.pose_as_matrix:
            T = np.eye(4)
            T[:3, :3] = xmat
            T[:3, 3] = xpos
            return T
        else:
            return xmat, xpos

    def get_jacobian(self) -> np.ndarray:
        """Compute 6x7 geometric Jacobian at the EE site (world frame)."""
        Jp = np.zeros((3, self.model.nv))
        Jr = np.zeros((3, self.model.nv))
        mujoco.mj_jacSite(self.model, self.data, Jp, Jr, self.ee_site_id)
        # Select the 7 DoFs corresponding to the arm
        cols = self.dqaddr
        J = np.vstack([Jp[:, cols], Jr[:, cols]])  # 6x7
        return J

    # ----------------------------- Actuation API -----------------------------

    def set_torques(self, tau: Iterable[float]):
        tau = _to_np(tau)
        assert tau.shape == (7,), f"Expected (7,) torques, got {tau.shape}"
        # Write into the actuator control buffer in the right order
        self.data.ctrl[self.actuator_ids] = tau

    # Popular alias names used in various codebases
    exec_torque_cmd = set_torques
    send_joint_torques = set_torques

    def zero_torques(self):
        self.set_torques(np.zeros(7))

    # ----------------------------- Simulation Loop ---------------------------

    def step(self, n: int = 1):
        for _ in range(int(n)):
            mujoco.mj_step(self.model, self.data)
            if self._viewer is not None:
                self._viewer.sync()
            # Enforce wall-clock step if running interactively
            # (keeps `dt` close to real time when viewer is open)
            if self.cfg.viewer:
                now = time.time()
                sleep_dt = max(0.0, self.dt - (now - self._last_step_t))
                if sleep_dt > 0:
                    time.sleep(sleep_dt)
                self._last_step_t = time.time()

    def reset(self, q: Optional[Iterable[float]] = None, dq: Optional[Iterable[float]] = None):
        mujoco.mj_resetData(self.model, self.data)
        if q is not None:
            q = _to_np(q)
            assert q.shape == (7,)
            self.data.qpos[self.qaddr] = q
        if dq is not None:
            dq = _to_np(dq)
            assert dq.shape == (7,)
            self.data.qvel[self.dqaddr] = dq
        mujoco.mj_forward(self.model, self.data)
        self.zero_torques()

    def close(self):
        if self._viewer is not None:
            try:
                self._viewer.close()
            except Exception:
                pass
            self._viewer = None

    # Context manager niceties
    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


# ------------------------------ Public Factory ------------------------------

class _HardwareShim:
    
    def __init__(self):
        try:
            from franka_interface import FrankaArm  # type: ignore
        except Exception as e:
            raise RuntimeError(
                "Hardware interface not available. Set use_sim=True for MuJoCo, or install the Franka interface."
            ) from e
        self._robot = FrankaArm()

    def get_joints(self):
        return self._robot.get_joints()

    def get_joint_positions(self):
        return self._robot.get_joints()

    def get_joint_velocities(self):
        return self._robot.get_joint_velocities()

    def get_end_effector_pose(self):
        return self._robot.get_pose()  # adjust if your hardware API differs

    def get_jacobian(self):
        return self._robot.get_ee_jacobian()

    def set_torques(self, tau):
        return self._robot.set_torques(tau)

    exec_torque_cmd = set_torques
    send_joint_torques = set_torques

    def zero_torques(self):
        return self._robot.set_torques(np.zeros(7))

    def step(self, n: int = 1):
        # No-op for hardware; keep signature compatible.
        pass

    def reset(self, q=None, dq=None):
        # On hardware, you'd replace this with a homing / go-to-start.
        pass

    def close(self):
        # No-op for hardware
        pass


def get_robot_interface(
    use_sim: Optional[bool] = None,
    model_xml: Optional[str] = None,
    dt: float = 0.002,
    viewer: bool = True,
    joint_names: Optional[Iterable[str]] = None,
    ee_site: Optional[str] = None,
    pose_as_matrix: bool = True,
    init_q: Optional[Iterable[float]] = None
):
    """Factory returning an object that quacks like the hardware interface.

    Decide between MuJoCo sim and hardware using (in order of precedence):
    - the `use_sim` argument
    - env var `USE_SIM` in {"1", "true", "True"}

    Parameters other than `use_sim` are ignored for hardware and forwarded to
    the simulator when `use_sim=True`.
    """
    if use_sim is None:
        env = os.getenv("USE_SIM", "0").lower()
        use_sim = env in ("1", "true", "yes", "y")

    if not use_sim:
        return _HardwareShim()

    if model_xml is None:
        raise ValueError(
            "When use_sim=True you must provide a 'model_xml' path to a Franka MJCF (XML)."
        )

    cfg = SimConfig(
        model_xml=model_xml,
        dt=dt,
        viewer=viewer,
        joint_names=tuple(joint_names) if joint_names is not None else SimConfig.__annotations__["joint_names"],
        ee_site=ee_site if ee_site is not None else SimConfig.__annotations__["ee_site"],
        pose_as_matrix=pose_as_matrix,
        init_q=tuple(init_q) if init_q is not None else None,
    )
    # Fix for dataclass default type names above when args are None
    if isinstance(cfg.joint_names, str) or cfg.joint_names is SimConfig.__annotations__["joint_names"]:
        cfg.joint_names = (
            "panda0_joint1", "panda0_joint2", "panda0_joint3", "panda0_joint4",
            "panda0_joint5", "panda0_joint6", "panda0_joint7",
        )
    if cfg.ee_site is SimConfig.__annotations__["ee_site"]:
        cfg.ee_site = "end_effector"

    return FrankaSim(cfg)


# ------------------------------ Demo / Testing ------------------------------

if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser(description="Quick check for the MuJoCo Franka adapter")
    p.add_argument("--xml", dest="xml", required=True, help="Path to Franka MJCF XML")
    p.add_argument("--viewer", action="store_true", help="Open MuJoCo viewer")
    p.add_argument("--seconds", type=float, default=5.0, help="Run time in seconds")
    args = p.parse_args()

    robot = get_robot_interface(use_sim=True, model_xml=args.xml, viewer=args.viewer)
    print("q0:", robot.get_joints())
    robot.zero_torques()

    # Simple gravity-only run (no control law) for a few seconds
    steps = int(args.seconds / robot.dt)
    for _ in range(steps):
        robot.step()
    print("Done. EE pose:\n", robot.get_end_effector_pose())
