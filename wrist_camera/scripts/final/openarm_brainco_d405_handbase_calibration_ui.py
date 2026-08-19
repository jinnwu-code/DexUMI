#!/usr/bin/env python3
"""Right-arm Record3D iPhone to wrist calibration UI for IsaacLab."""

from __future__ import annotations

import argparse
import csv
import json
import os
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Optional

CASADI_IMPORT_ERROR = None
try:
    import casadi
    import pinocchio as pin
    from pinocchio import casadi as cpin
except Exception as exc:
    CASADI_IMPORT_ERROR = exc
    casadi = None
    pin = None
    cpin = None

import numpy as np

from isaaclab.app import AppLauncher


DEXUMI_ROOT = Path("/home/jinnn/DexUMI")
DEFAULT_DATASET_ROOT = DEXUMI_ROOT / "wrist_camera" / "calibration_datasets" / "iphone_handbase"
DEFAULT_CALIBRATION_JSON = DEXUMI_ROOT / "wrist_camera" / "calibration" / "iphone_right_wrist_from_record3d.json"
DEFAULT_COMPUTE_SCRIPT = DEXUMI_ROOT / "wrist_camera" / "scripts" / "final" / "compute_d405_handbase_calibration.py"
DEFAULT_DEXUMI_PYTHON = os.environ.get("DEXUMI_PYTHON", "/home/jinnn/anaconda3/envs/dexumi/bin/python")
RIGHT_MID_ARM_POSE = np.asarray([-0.41, 1.62, 0.38, 1.01, 0.31, 0.16, 0.55], dtype=np.float64)
RIGHT_ZERO_ARM_POSE = np.zeros(7, dtype=np.float64)
ARM_DOF = 7


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--num_envs", type=int, default=1)
parser.add_argument("--camera_eye", type=float, nargs=3, default=[2.4, 2.0, 1.8])
parser.add_argument("--camera_lookat", type=float, nargs=3, default=[0.0, 0.0, 0.65])
parser.add_argument("--pose-host", "--raw-odom-host", dest="pose_host", default="127.0.0.1")
parser.add_argument("--pose-port", "--raw-odom-port", dest="pose_port", type=int, default=5025)
parser.add_argument("--robot-state-host", default="127.0.0.1")
parser.add_argument("--robot-state-port", type=int, default=5016)
parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
parser.add_argument("--calibration-json", type=Path, default=DEFAULT_CALIBRATION_JSON)
parser.add_argument("--compute-script", type=Path, default=DEFAULT_COMPUTE_SCRIPT)
parser.add_argument("--dexumi-python", default=DEFAULT_DEXUMI_PYTHON)
parser.add_argument("--jog-linear-speed", type=float, default=0.03, help="m/s in right hand-base local axes.")
parser.add_argument("--jog-angular-speed-deg", type=float, default=8.0, help="deg/s in right hand-base local axes.")
parser.add_argument("--max-sample-age-ms", type=float, default=150.0)
parser.add_argument("--max-pair-skew-ms", type=float, default=80.0)
parser.add_argument("--max-capture-joint-speed-rad-s", type=float, default=0.05)
parser.add_argument("--max-hand-radius-m", type=float, default=0.18)
parser.add_argument("--min-hand-z", type=float, default=0.08)
parser.add_argument("--max-hand-z", type=float, default=1.20)
parser.add_argument("--max-joint-speed-rad-s", type=float, default=0.45)
parser.add_argument("--safe-init-duration-s", type=float, default=6.0)
parser.add_argument("--safe-zero-duration-s", type=float, default=6.0)
parser.add_argument(
    "--skip-safe-init",
    action="store_true",
    help="Deprecated compatibility flag. The robot never starts automatically; use the start robot button.",
)
parser.add_argument("--start-robot-connect-timeout-s", type=float, default=15.0)
parser.add_argument("--teleop-publish", action="store_true", help="Publish right-arm targets to the real robot bridge.")
parser.add_argument("--teleop-publish-host", default="0.0.0.0")
parser.add_argument("--teleop-publish-port", type=int, default=5015)
parser.add_argument("--teleop-publish-rate-hz", type=float, default=60.0)
parser.add_argument("--init-broadcast-s", type=float, default=3.0)
parser.add_argument("--casadi-trans-weight", type=float, default=50.0)
parser.add_argument("--casadi-rot-weight", type=float, default=1.0)
parser.add_argument("--casadi-reg-weight", type=float, default=0.02)
parser.add_argument("--casadi-smooth-weight", type=float, default=0.1)
parser.add_argument("--casadi-ipopt-max-iter", type=int, default=30)
parser.add_argument("--casadi-ipopt-tol", type=float, default=1e-4)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch

import omni
try:
    import omni.ui as ui
except Exception:
    ui = None
from pxr import Gf, UsdGeom

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
from isaaclab.utils import math as math_utils
from isaaclab_assets.robots.openarm_brainco import OPENARM_BRAINCO_CFG


ISAACLAB_ROOT = Path(os.environ.get("ISAACLAB_ROOT", "/home/jinnn/IsaacLab"))
OPENARM_BRAINCO_URDF_PATH = (
    ISAACLAB_ROOT
    / "source"
    / "isaaclab_assets"
    / "data"
    / "openarm_brainco_URDF"
    / "openarm_bimanual_brainco.urdf"
)


class OpenArmD405CalibrationSceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(prim_path="/World/defaultGroundPlane", spawn=sim_utils.GroundPlaneCfg())
    dome_light = AssetBaseCfg(
        prim_path="/World/Light",
        spawn=sim_utils.DomeLightCfg(intensity=2200.0, color=(0.75, 0.75, 0.75)),
    )
    OpenArmBrainco = OPENARM_BRAINCO_CFG.replace(prim_path="{ENV_REGEX_NS}/OpenArmBrainco")


def _arm_joint_names(side: str) -> list[str]:
    return [f"openarm_{side}_joint{i}" for i in range(1, ARM_DOF + 1)]


def _get_body_idx(robot, candidates: list[str]) -> tuple[int, str]:
    names = list(robot.body_names)
    for name in candidates:
        if name in names:
            return names.index(name), name
    raise RuntimeError(f"Could not resolve body from candidates={candidates}. available={names}")


def _get_body_pose_w(robot, body_idx: int) -> torch.Tensor:
    return robot.data.body_link_pose_w[:, body_idx, :7].clone()


def _quat_normalize_wxyz(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(q))
    if norm < 1e-12:
        return np.asarray([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return q / norm


def _quat_to_matrix_wxyz(q: np.ndarray) -> np.ndarray:
    w, x, y, z = _quat_normalize_wxyz(q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _matrix_to_quat_wxyz(mat: np.ndarray) -> np.ndarray:
    m = np.asarray(mat, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(m))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        q = np.array(
            [
                0.25 * scale,
                (m[2, 1] - m[1, 2]) / scale,
                (m[0, 2] - m[2, 0]) / scale,
                (m[1, 0] - m[0, 1]) / scale,
            ],
            dtype=np.float64,
        )
    else:
        i = int(np.argmax(np.diag(m)))
        if i == 0:
            scale = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
            q = np.array(
                [
                    (m[2, 1] - m[1, 2]) / scale,
                    0.25 * scale,
                    (m[0, 1] + m[1, 0]) / scale,
                    (m[0, 2] + m[2, 0]) / scale,
                ],
                dtype=np.float64,
            )
        elif i == 1:
            scale = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
            q = np.array(
                [
                    (m[0, 2] - m[2, 0]) / scale,
                    (m[0, 1] + m[1, 0]) / scale,
                    0.25 * scale,
                    (m[1, 2] + m[2, 1]) / scale,
                ],
                dtype=np.float64,
            )
        else:
            scale = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
            q = np.array(
                [
                    (m[1, 0] - m[0, 1]) / scale,
                    (m[0, 2] + m[2, 0]) / scale,
                    (m[1, 2] + m[2, 1]) / scale,
                    0.25 * scale,
                ],
                dtype=np.float64,
            )
    return _quat_normalize_wxyz(q)


def _pose7_to_matrix(pose7: np.ndarray) -> np.ndarray:
    pose7 = np.asarray(pose7, dtype=np.float64).reshape(7)
    transform = np.eye(4, dtype=np.float64)
    transform[:3, 3] = pose7[:3]
    transform[:3, :3] = _quat_to_matrix_wxyz(pose7[3:7])
    return transform


def _matrix_to_pose7(transform: np.ndarray) -> np.ndarray:
    transform = np.asarray(transform, dtype=np.float64).reshape(4, 4)
    return np.concatenate([transform[:3, 3], _matrix_to_quat_wxyz(transform[:3, :3])])


def _quat_wxyz_from_rpy_deg(rpy_deg: np.ndarray) -> np.ndarray:
    rpy_rad = np.deg2rad(np.asarray(rpy_deg, dtype=np.float64).reshape(3))
    quat = math_utils.quat_from_euler_xyz(
        torch.tensor([rpy_rad[0]], dtype=torch.float32),
        torch.tensor([rpy_rad[1]], dtype=torch.float32),
        torch.tensor([rpy_rad[2]], dtype=torch.float32),
    )[0]
    return quat.cpu().numpy().astype(np.float64)


def _rigid_inverse(transform: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ transform[:3, 3]
    return result


def _rotation_axis(axis: int, angle_rad: float) -> np.ndarray:
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    if axis == 0:
        return np.asarray([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)
    if axis == 1:
        return np.asarray([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)
    return np.asarray([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _get_or_add_xform_ops(prim_path: str):
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        raise ValueError(f"Invalid prim path for xform ops: {prim_path}")
    xformable = UsdGeom.Xformable(prim)
    t_op = None
    r_op = None
    s_op = None
    for op in xformable.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            t_op = op
        elif op.GetOpType() == UsdGeom.XformOp.TypeOrient:
            r_op = op
        elif op.GetOpType() == UsdGeom.XformOp.TypeScale:
            s_op = op
    if t_op is None:
        t_op = xformable.AddTranslateOp()
    if r_op is None:
        r_op = xformable.AddOrientOp()
    if s_op is None:
        s_op = xformable.AddScaleOp()
        s_op.Set(Gf.Vec3f(1.0, 1.0, 1.0))
    return t_op, r_op, s_op


def _set_xform_pose_wxyz(prim_path: str, pos_xyz: np.ndarray, quat_wxyz: np.ndarray) -> None:
    t_op, r_op, _ = _get_or_add_xform_ops(prim_path)
    p = np.asarray(pos_xyz, dtype=float).reshape(3)
    q = _quat_normalize_wxyz(quat_wxyz)
    t_op.Set(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2])))
    r_op.Set(Gf.Quatd(float(q[0]), Gf.Vec3d(float(q[1]), float(q[2]), float(q[3]))))


def _set_prim_visibility(prim_path: str, visible: bool) -> None:
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        return
    imageable = UsdGeom.Imageable(prim)
    imageable.MakeVisible() if visible else imageable.MakeInvisible()


def _spawn_axes_debug(parent_path: str, axis_len: float = 0.09, axis_thick: float = 0.006) -> str:
    sim_utils.create_prim(parent_path, "Xform")
    x_cfg = sim_utils.CuboidCfg(
        size=(axis_len, axis_thick, axis_thick),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.95, 0.2, 0.2), metallic=0.0, roughness=0.6),
    )
    y_cfg = sim_utils.CuboidCfg(
        size=(axis_thick, axis_len, axis_thick),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.2, 0.9, 0.2), metallic=0.0, roughness=0.6),
    )
    z_cfg = sim_utils.CuboidCfg(
        size=(axis_thick, axis_thick, axis_len),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.2, 0.45, 0.95), metallic=0.0, roughness=0.6),
    )
    x_cfg.func(f"{parent_path}/x_axis", x_cfg, translation=(axis_len * 0.5, 0.0, 0.0))
    y_cfg.func(f"{parent_path}/y_axis", y_cfg, translation=(0.0, axis_len * 0.5, 0.0))
    z_cfg.func(f"{parent_path}/z_axis", z_cfg, translation=(0.0, 0.0, axis_len * 0.5))
    return parent_path


class CasadiArmIKSolver:
    def __init__(
        self,
        urdf_path: Path,
        arm_joint_names: list[str],
        ee_frame_candidates: list[str],
        trans_weight: float,
        rot_weight: float,
        reg_weight: float,
        smooth_weight: float,
        ipopt_max_iter: int,
        ipopt_tol: float,
    ) -> None:
        if casadi is None or pin is None or cpin is None:
            detail = repr(CASADI_IMPORT_ERROR) if CASADI_IMPORT_ERROR is not None else "unknown import error"
            raise ImportError(f"Missing solver dependencies: casadi/pinocchio are required. import_detail={detail}")

        self.robot = pin.RobotWrapper.BuildFromURDF(str(urdf_path), [str(urdf_path.parent)])
        joint_ids = [self.robot.model.getJointId(name) for name in arm_joint_names]
        if any(joint_id == 0 for joint_id in joint_ids):
            missing = [name for name, joint_id in zip(arm_joint_names, joint_ids, strict=True) if joint_id == 0]
            raise RuntimeError(f"URDF is missing arm joints: {missing}")
        locked_ids = [joint.id for joint in self.robot.model.joints if joint.id not in joint_ids and joint.id != 0]
        ref_q = np.zeros(self.robot.model.nq)
        self.reduced_robot = self.robot.buildReducedRobot(locked_ids, ref_q)

        self.ee_frame_id = None
        for name in ee_frame_candidates:
            frame_id = self.reduced_robot.model.getFrameId(name)
            if frame_id < len(self.reduced_robot.model.frames):
                self.ee_frame_id = frame_id
                break
        if self.ee_frame_id is None:
            raise RuntimeError(f"Could not find EE frame from candidates={ee_frame_candidates}")

        self.cmodel = cpin.Model(self.reduced_robot.model)
        self.cdata = self.cmodel.createData()
        self.cq = casadi.SX.sym("q", self.reduced_robot.model.nq, 1)
        cpin.framesForwardKinematics(self.cmodel, self.cdata, self.cq)
        ee_pose = self.cdata.oMf[self.ee_frame_id]
        self.fk_pos = casadi.Function("fk_pos", [self.cq], [ee_pose.translation])
        self.fk_rot = casadi.Function("fk_rot", [self.cq], [ee_pose.rotation])

        self._solver_nq = self.reduced_robot.model.nq
        reduced_names = [
            self.reduced_robot.model.names[self.reduced_robot.model.joints[joint_id].id]
            for joint_id in range(1, self.reduced_robot.model.njoints)
        ]
        self._joint_to_solver_idx = np.asarray([reduced_names.index(name) for name in arm_joint_names], dtype=np.int64)

        self.opti = casadi.Opti()
        self.var_q = self.opti.variable(self._solver_nq)
        self.param_tf = self.opti.parameter(4, 4)
        self.var_q_last = self.opti.parameter(self._solver_nq)

        pos = self.fk_pos(self.var_q)
        rot = self.fk_rot(self.var_q)
        target_pos = self.param_tf[:3, 3]
        target_rot = self.param_tf[:3, :3]
        trans_cost = casadi.sumsqr(pos - target_pos)
        rot_cost = casadi.sumsqr(rot - target_rot)
        reg_cost = casadi.sumsqr(self.var_q)
        smooth_cost = casadi.sumsqr(self.var_q - self.var_q_last)
        self.opti.subject_to(
            self.opti.bounded(
                self.reduced_robot.model.lowerPositionLimit,
                self.var_q,
                self.reduced_robot.model.upperPositionLimit,
            )
        )
        self.opti.minimize(
            float(trans_weight) * trans_cost
            + float(rot_weight) * rot_cost
            + float(reg_weight) * reg_cost
            + float(smooth_weight) * smooth_cost
        )
        self.opti.solver(
            "ipopt",
            {
                "expand": True,
                "detect_simple_bounds": True,
                "print_time": False,
                "ipopt.sb": "yes",
                "ipopt.print_level": 0,
                "ipopt.max_iter": int(max(ipopt_max_iter, 1)),
                "ipopt.tol": float(max(ipopt_tol, 1e-8)),
                "ipopt.acceptable_tol": max(float(ipopt_tol) * 5.0, 1e-8),
                "ipopt.acceptable_iter": 5,
                "ipopt.warm_start_init_point": "yes",
            },
        )
        self._q_init_solver = np.zeros(self._solver_nq, dtype=np.float64)
        self._warn_ts_last = 0.0

    def _desired_to_solver_q(self, q_desired: np.ndarray) -> np.ndarray:
        q = self._q_init_solver.copy()
        q[self._joint_to_solver_idx] = np.asarray(q_desired, dtype=np.float64).reshape(-1)
        return q

    def _solver_to_desired_q(self, q_solver: np.ndarray) -> np.ndarray:
        return np.asarray(q_solver, dtype=np.float64).reshape(-1)[self._joint_to_solver_idx].copy()

    def forward_kinematics(self, q_desired: np.ndarray) -> np.ndarray:
        q_solver = self._desired_to_solver_q(q_desired)
        transform = np.eye(4, dtype=np.float64)
        transform[:3, 3] = np.asarray(self.fk_pos(q_solver), dtype=np.float64).reshape(3)
        transform[:3, :3] = np.asarray(self.fk_rot(q_solver), dtype=np.float64).reshape(3, 3)
        return transform

    def solve_ik(self, target_pose_4x4: np.ndarray, current_q_desired: np.ndarray | None = None) -> np.ndarray:
        if current_q_desired is not None:
            self._q_init_solver = self._desired_to_solver_q(current_q_desired)
        self.opti.set_initial(self.var_q, self._q_init_solver)
        self.opti.set_value(self.var_q_last, self._q_init_solver)
        self.opti.set_value(self.param_tf, np.asarray(target_pose_4x4, dtype=np.float64))
        try:
            self.opti.solve()
            q_solver = np.asarray(self.opti.value(self.var_q), dtype=np.float64).reshape(-1)
        except Exception as exc:
            if time.time() - self._warn_ts_last > 1.0:
                print(f"[WARN] CasADi IK solve failed, using last/debug value: {exc}")
                self._warn_ts_last = time.time()
            try:
                q_solver = np.asarray(self.opti.debug.value(self.var_q), dtype=np.float64).reshape(-1)
            except Exception:
                q_solver = self._q_init_solver.copy()
        self._q_init_solver = q_solver.copy()
        return self._solver_to_desired_q(q_solver)


class TcpJointTargetPublisher:
    def __init__(self, host: str, port: int, enabled: bool) -> None:
        self.enabled = enabled
        self._client = None
        self._server = None
        self._addr = None
        if not enabled:
            return
        self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server.bind((host, port))
        self._server.listen(1)
        self._server.settimeout(0.001)
        print(f"[INFO] Publishing right-arm joint targets on {host}:{port}")

    def _accept_if_needed(self) -> None:
        if not self.enabled or self._server is None or self._client is not None:
            return
        try:
            client, addr = self._server.accept()
        except socket.timeout:
            return
        self._client = client
        self._addr = addr
        self._client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"[INFO] Teleoperation bridge connected: {addr}")

    def send(self, payload: dict) -> bool:
        if not self.enabled:
            return False
        self._accept_if_needed()
        if self._client is None:
            return False
        msg = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        try:
            self._client.sendall(msg)
            return True
        except OSError:
            print("[WARN] Teleoperation bridge disconnected.")
            try:
                self._client.close()
            except OSError:
                pass
            self._client = None
            self._addr = None
            return False

    def close(self) -> None:
        for sock in (self._client, self._server):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass


class JsonLineClient:
    def __init__(self, host: str, port: int, label: str, timeout: float = 0.05) -> None:
        self.host = host
        self.port = int(port)
        self.label = label
        self.timeout = timeout
        self.sock: socket.socket | None = None
        self.file = None
        self.last_connect_try = 0.0
        self.status = f"{self.label}: disconnected"

    def close(self) -> None:
        if self.file is not None:
            try:
                self.file.close()
            except OSError:
                pass
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.file = None
        self.sock = None

    def _connect(self) -> bool:
        if self.sock is not None and self.file is not None:
            return True
        now = time.time()
        if now - self.last_connect_try < 1.0:
            return False
        self.last_connect_try = now
        try:
            self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
            self.sock.settimeout(self.timeout)
            self.file = self.sock.makefile("rwb")
            self.status = f"{self.label}: connected {self.host}:{self.port}"
            return True
        except OSError as exc:
            self.close()
            self.status = f"{self.label}: waiting ({exc})"
            return False

    def request(self, cmd: str) -> dict | None:
        if not self._connect() or self.file is None:
            return None
        try:
            self.file.write((json.dumps({"cmd": cmd}) + "\n").encode("utf-8"))
            self.file.flush()
            line = self.file.readline()
            if not line:
                raise OSError("connection closed")
            response = json.loads(line.decode("utf-8"))
            if response.get("ok"):
                self.status = f"{self.label}: streaming"
            else:
                self.status = f"{self.label}: " + str(response.get("error", "error"))
            return response
        except (OSError, json.JSONDecodeError) as exc:
            self.status = f"{self.label}: lost connection ({exc})"
            self.close()
            return None


class CalibrationControlPanel:
    def __init__(self) -> None:
        self.available = ui is not None
        self.active: set[str] = set()
        self.start_record_requested = False
        self.capture_point_requested = False
        self.end_record_requested = False
        self.compute_requested = False
        self.load_calibration_requested = False
        self.start_robot_requested = False
        self.zero_robot_requested = False
        self.status_label = None
        self.record_label = None
        self.action_status = "Starting."
        self.live_status = ""
        self.linear_speed_model = None
        self.angular_speed_model = None
        self.max_joint_speed_model = None
        self.axis_visibility = {"sim": True, "actual": True, "iphone": True}
        self.axis_buttons = {}
        if not self.available:
            return
        self.linear_speed_model = ui.SimpleFloatModel(float(np.clip(args_cli.jog_linear_speed, 0.005, 0.05)))
        self.angular_speed_model = ui.SimpleFloatModel(float(np.clip(args_cli.jog_angular_speed_deg, 1.0, 15.0)))
        self.max_joint_speed_model = ui.SimpleFloatModel(float(np.clip(args_cli.max_joint_speed_rad_s, 0.05, 0.45)))
        self.window = ui.Window("iPhone Wrist Calibration", width=500, height=760)
        self.window.visible = True
        with self.window.frame:
            with ui.VStack(spacing=8):
                ui.Label("Right Hand Local Jog", height=22)
                with ui.HStack(height=32):
                    self._jog_button("+X", "x+")
                    self._jog_button("-X", "x-")
                    self._jog_button("+Y", "y+")
                    self._jog_button("-Y", "y-")
                    self._jog_button("+Z", "z+")
                    self._jog_button("-Z", "z-")
                with ui.HStack(height=32):
                    self._jog_button("+Rx", "rx+")
                    self._jog_button("-Rx", "rx-")
                    self._jog_button("+Ry", "ry+")
                    self._jog_button("-Ry", "ry-")
                    self._jog_button("+Rz", "rz+")
                    self._jog_button("-Rz", "rz-")
                self._speed_slider("Linear speed", self.linear_speed_model, 0.005, 0.05, "m/s", 3)
                self._speed_slider("Angular speed", self.angular_speed_model, 1.0, 15.0, "deg/s", 1)
                self._speed_slider("Joint speed limit", self.max_joint_speed_model, 0.05, 0.45, "rad/s", 2)
                ui.Label("Recording / Calibration", height=22)
                with ui.HStack(height=32):
                    ui.Button("Start Session", width=125, clicked_fn=self._start_record)
                    ui.Button("Capture Point", width=125, clicked_fn=self._capture_point)
                    ui.Button("Save Session", width=125, clicked_fn=self._end_record)
                with ui.HStack(height=32):
                    ui.Button("Calibration Computation", width=190, clicked_fn=self._compute)
                    ui.Button("Load Calibration", width=140, clicked_fn=self._load_calibration)
                ui.Label("Robot", height=22)
                with ui.HStack(height=32):
                    ui.Button("start robot", width=140, clicked_fn=self._start_robot)
                    ui.Button("zero robot", width=140, clicked_fn=self._zero_robot)
                ui.Label("Axis Visibility", height=22)
                with ui.HStack(height=32):
                    self._axis_toggle_button("Sim Wrist", "sim")
                    self._axis_toggle_button("Actual Wrist", "actual")
                    self._axis_toggle_button("iPhone Wrist", "iphone")
                self.record_label = ui.Label("session: off points=0", height=22)
                self.status_label = ui.Label("Starting.", word_wrap=True, height=155)

    def _jog_button(self, label: str, key: str) -> None:
        ui.Button(
            label,
            width=62,
            mouse_pressed_fn=lambda _x, _y, _b, _m, k=key: self.active.add(k),
            mouse_released_fn=lambda _x, _y, _b, _m, k=key: self.active.discard(k),
        )

    def _speed_slider(self, label: str, model: Any, minimum: float, maximum: float, unit: str, precision: int) -> None:
        with ui.HStack(height=26):
            ui.Label(label, width=125)
            ui.FloatSlider(min=minimum, max=maximum, width=220, model=model)
            ui.FloatField(model=model, width=62, precision=precision)
            ui.Label(unit, width=48)

    @property
    def jog_linear_speed(self) -> float:
        if self.linear_speed_model is None:
            return float(args_cli.jog_linear_speed)
        return float(np.clip(self.linear_speed_model.get_value_as_float(), 0.005, 0.05))

    @property
    def jog_angular_speed_deg(self) -> float:
        if self.angular_speed_model is None:
            return float(args_cli.jog_angular_speed_deg)
        return float(np.clip(self.angular_speed_model.get_value_as_float(), 1.0, 15.0))

    @property
    def max_joint_speed_rad_s(self) -> float:
        if self.max_joint_speed_model is None:
            return min(float(args_cli.max_joint_speed_rad_s), 0.45)
        return float(np.clip(self.max_joint_speed_model.get_value_as_float(), 0.05, 0.45))

    def _start_record(self) -> None:
        self.start_record_requested = True

    def _capture_point(self) -> None:
        self.capture_point_requested = True

    def _end_record(self) -> None:
        self.end_record_requested = True

    def _compute(self) -> None:
        self.compute_requested = True

    def _load_calibration(self) -> None:
        self.load_calibration_requested = True

    def _start_robot(self) -> None:
        self.start_robot_requested = True

    def _zero_robot(self) -> None:
        self.zero_robot_requested = True

    def _axis_toggle_button(self, label: str, key: str) -> None:
        button = ui.Button(f"{label}: ON", width=135, clicked_fn=lambda k=key, text=label: self._toggle_axis(k, text))
        self.axis_buttons[key] = button

    def _toggle_axis(self, key: str, label: str) -> None:
        self.axis_visibility[key] = not self.axis_visibility[key]
        self.axis_buttons[key].text = f"{label}: {'ON' if self.axis_visibility[key] else 'OFF'}"

    def update_status(self, text: str) -> None:
        self.action_status = text
        self._refresh_status()

    def update_live_status(self, text: str) -> None:
        self.live_status = text
        self._refresh_status()

    def _refresh_status(self) -> None:
        if self.status_label is not None:
            self.status_label.text = self.action_status + ("\n" + self.live_status if self.live_status else "")

    def update_recording(self, recording: bool, samples: int) -> None:
        if self.record_label is not None:
            self.record_label.text = f"session: {'on' if recording else 'off'} points={samples}"


@dataclass
class EpisodeBuffer:
    session_dir: Path
    rows: list[dict]
    raw_poses: list[np.ndarray]
    iphone_world_poses: list[np.ndarray]
    hand_world_poses: list[np.ndarray]
    hand_relative_poses: list[np.ndarray]
    joints: list[np.ndarray]
    events: list[dict]
    start_hand_world: np.ndarray


class OpenArmD405HandbaseCalibrationApp:
    def __init__(self, sim: sim_utils.SimulationContext, scene: InteractiveScene) -> None:
        self.sim = sim
        self.scene = scene
        self.sim_dt = sim.get_physics_dt()
        self.robot = scene["OpenArmBrainco"]
        self.panel = CalibrationControlPanel()
        self.pose_client = JsonLineClient(str(args_cli.pose_host), int(args_cli.pose_port), "iPhone pose")
        self.robot_state_client = JsonLineClient(
            str(args_cli.robot_state_host), int(args_cli.robot_state_port), "actual joints"
        )
        self.publisher = TcpJointTargetPublisher(
            str(args_cli.teleop_publish_host),
            int(args_cli.teleop_publish_port),
            enabled=bool(args_cli.teleop_publish),
        )

        self.scene.reset()
        self.robot.reset()
        self.robot.write_root_state_to_sim(self.robot.data.default_root_state.clone())
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos.clone(), self.robot.data.default_joint_vel.clone())
        for _ in range(24):
            self.robot.set_joint_position_target(self.robot.data.default_joint_pos.clone())
            self.scene.write_data_to_sim()
            self.sim.step()
            self.scene.update(self.sim_dt)

        self.right_arm_names = _arm_joint_names("right")
        self.right_arm_ids, _ = self.robot.find_joints(self.right_arm_names, preserve_order=True)
        self.right_hand_body_idx, self.right_hand_body_name = _get_body_idx(
            self.robot, ["openarm_right_hand_base_link", "openarm_right_link7"]
        )
        limits = self.robot.data.joint_pos_limits[0, self.right_arm_ids, :].detach().cpu().numpy().astype(np.float64)
        self.right_arm_lows = limits[:, 0]
        self.right_arm_highs = limits[:, 1]
        self.initial_q = self.robot.data.joint_pos[0, self.right_arm_ids].detach().cpu().numpy().astype(np.float64)
        self.current_q_target = self.initial_q.copy()
        self.desired_hand_world = self._sim_hand_world_matrix()
        self.initial_hand_world = self.desired_hand_world.copy()
        self.calibration_matrix: np.ndarray | None = None
        self.calibration_loaded = False
        self.iphone_preview_active = False
        self.latest_raw_pose = np.eye(4, dtype=np.float64)
        self.latest_actual_hand_world: np.ndarray | None = None
        self.latest_actual_q: np.ndarray | None = None
        self.latest_pose_sample: dict | None = None
        self.latest_robot_sample: dict | None = None
        self.calibrated_visual_origin_world_from_hand0 = self.initial_hand_world.copy()
        self.recording = False
        self.session_dir: Path | None = None
        self.episode: EpisodeBuffer | None = None
        self.compute_thread: threading.Thread | None = None
        self.compute_status = ""
        self.robot_started = not bool(args_cli.teleop_publish)
        self.robot_start_in_progress = False
        self.robot_status = (
            "robot: sim-only"
            if not bool(args_cli.teleop_publish)
            else "robot: locked; start bridge, then click start robot"
        )

        self.sim_wrist_axes = _spawn_axes_debug("/World/SimWristAxes", axis_len=0.09)
        self.actual_wrist_axes = _spawn_axes_debug("/World/ActualWristAxes", axis_len=0.095)
        self.iphone_predicted_wrist_axes = _spawn_axes_debug("/World/IPhonePredictedWristAxes", axis_len=0.085)

        self.ik_solver = CasadiArmIKSolver(
            urdf_path=OPENARM_BRAINCO_URDF_PATH,
            arm_joint_names=self.right_arm_names,
            ee_frame_candidates=["openarm_right_hand_base_link", "openarm_right_link7"],
            trans_weight=float(args_cli.casadi_trans_weight),
            rot_weight=float(args_cli.casadi_rot_weight),
            reg_weight=float(args_cli.casadi_reg_weight),
            smooth_weight=float(args_cli.casadi_smooth_weight),
            ipopt_max_iter=int(args_cli.casadi_ipopt_max_iter),
            ipopt_tol=float(args_cli.casadi_ipopt_tol),
        )

        self.desired_hand_world = self._sim_hand_world_matrix()
        self.initial_hand_world = self.desired_hand_world.copy()
        self.calibrated_visual_origin_world_from_hand0 = self.initial_hand_world.copy()
        _set_prim_visibility(self.actual_wrist_axes, False)
        _set_prim_visibility(self.iphone_predicted_wrist_axes, False)
        self.panel.update_status("Ready. Start the iPhone pose and actual-joint servers, then click start robot.")

    def close(self) -> None:
        self.pose_client.close()
        self.robot_state_client.close()
        self.publisher.close()

    def _sim_hand_world_matrix(self) -> np.ndarray:
        pose = _get_body_pose_w(self.robot, self.right_hand_body_idx)[0].detach().cpu().numpy().astype(np.float64)
        return _pose7_to_matrix(pose)

    def _apply_right_arm_q(self, q: np.ndarray) -> None:
        q = np.clip(np.asarray(q, dtype=np.float64).reshape(ARM_DOF), self.right_arm_lows, self.right_arm_highs)
        robot_action = self.robot.data.joint_pos.clone()
        robot_action[:, self.right_arm_ids] = torch.tensor(q, device=self.robot.device, dtype=robot_action.dtype).unsqueeze(0)
        self.robot.set_joint_position_target(robot_action)
        self.current_q_target = q.copy()

    def _publish_right_arm_q(
        self,
        q: np.ndarray,
        msg_type: str = "openarm_brainco_joint_targets",
        allow_locked: bool = False,
    ) -> bool:
        if (
            msg_type == "openarm_brainco_joint_targets"
            and bool(args_cli.teleop_publish)
            and not self.robot_started
            and not allow_locked
        ):
            return False
        payload = {
            "type": msg_type,
            "ts": time.time(),
            "right": {
                "arm_joint_names": list(self.right_arm_names),
                "arm_positions": [float(v) for v in np.asarray(q, dtype=np.float64).reshape(-1)[:ARM_DOF]],
                "hand_joint_targets_rad": [0.0] * 6,
                "hand_joint_low_limits": [0.0] * 6,
                "hand_joint_high_limits": [0.0] * 6,
            },
        }
        return self.publisher.send(payload)

    def _step_sim_with_q(self, q: np.ndarray, publish_type: str | None = "openarm_brainco_joint_targets") -> None:
        self._apply_right_arm_q(q)
        if publish_type is not None:
            self._publish_right_arm_q(q, publish_type)
        self.scene.write_data_to_sim()
        self.sim.step()
        self.scene.update(self.sim_dt)

    def _safe_trajectory(
        self,
        waypoints: list[np.ndarray],
        duration_s: float,
        label: str,
        publish_type: str | None = "openarm_brainco_joint_targets",
    ) -> None:
        duration_s = max(float(duration_s), 0.5)
        segments = max(1, len(waypoints) - 1)
        steps_per_segment = max(2, int(duration_s / self.sim_dt / segments))
        self.panel.update_status(label)
        for start, end in zip(waypoints[:-1], waypoints[1:], strict=True):
            start = np.asarray(start, dtype=np.float64)
            end = np.asarray(end, dtype=np.float64)
            for step in range(steps_per_segment):
                if not simulation_app.is_running():
                    return
                alpha = (step + 1) / steps_per_segment
                alpha = 0.5 - 0.5 * np.cos(np.pi * alpha)
                q = start + alpha * (end - start)
                self._step_sim_with_q(q, publish_type=publish_type)

    def _wait_and_send_start_init_target(self) -> bool:
        if not bool(args_cli.teleop_publish):
            return True
        deadline = time.time() + max(float(args_cli.start_robot_connect_timeout_s), 0.1)
        while simulation_app.is_running() and time.time() < deadline:
            if self._publish_right_arm_q(self.initial_q, "openarm_brainco_init_targets"):
                # Prevent a stale zero target from taking over when a repeated init window expires.
                if not self._publish_right_arm_q(self.initial_q, allow_locked=True):
                    print("[WARN] Could not prime the post-init joint target.", flush=True)
                return True
            self.robot_status = "robot: waiting for bridge connection"
            self.panel.update_status(self.robot_status)
            self._step_sim_with_q(self.current_q_target, publish_type=None)
        return False

    def _safe_init_zero_mid_initial(self) -> None:
        if self.robot_start_in_progress:
            return
        if bool(args_cli.teleop_publish) and self.robot_started:
            self.robot_status = "robot: already started"
            self.panel.update_status(self.robot_status)
            return
        self.robot_start_in_progress = True
        self.panel.active.clear()
        self._end_recording_if_needed()
        self.panel.update_status("Safe init: zero -> mid -> initial. Jog and recording are disabled.")
        try:
            # The real bridge performs current->mid->target after one init message.
            # Normal joint targets stay locked until the sim-side init window ends.
            if not self._wait_and_send_start_init_target():
                self.robot_status = "robot: bridge not connected; start robot aborted"
                self.panel.update_status(self.robot_status)
                return
            self.robot_status = "robot: safe init running"
            self._safe_trajectory(
                [RIGHT_ZERO_ARM_POSE, RIGHT_MID_ARM_POSE, self.initial_q],
                float(args_cli.safe_init_duration_s),
                "Safe init running: zero -> mid -> initial.",
                publish_type=None,
            )
            self.robot_started = True
            self.current_q_target = self.initial_q.copy()
            self.desired_hand_world = self._sim_hand_world_matrix()
            self.robot_status = "robot: started"
            self.panel.update_status("Robot started. Jog buttons are enabled.")
        finally:
            self.robot_start_in_progress = False

    def _safe_zero_robot(self) -> None:
        if bool(args_cli.teleop_publish) and not self.robot_started:
            self.robot_status = "robot: not started; zero command ignored"
            self.panel.update_status(self.robot_status)
            return
        self._end_recording_if_needed()
        self.panel.active.clear()
        current = self.robot.data.joint_pos[0, self.right_arm_ids].detach().cpu().numpy().astype(np.float64)
        self.robot_status = "robot: safe zero running"
        self._safe_trajectory(
            [current, RIGHT_MID_ARM_POSE, RIGHT_ZERO_ARM_POSE],
            float(args_cli.safe_zero_duration_s),
            "Safe zero running: current -> mid -> zero.",
        )
        if bool(args_cli.teleop_publish):
            self.robot_started = False
        self.desired_hand_world = self._sim_hand_world_matrix()
        self.robot_status = "robot: zeroed and locked"
        self.panel.update_status("Robot moved to zero through the safe midpoint.")

    def _solve_and_apply_desired_pose(self) -> None:
        if bool(args_cli.teleop_publish) and not self.robot_started:
            self._apply_right_arm_q(self.current_q_target)
            return
        root_pose = self.robot.data.root_link_pose_w[:, :7]
        root_pos = root_pose[:, 0:3]
        root_quat = root_pose[:, 3:7]
        desired_pose7 = _matrix_to_pose7(self.desired_hand_world)
        desired_pos_w = torch.tensor(desired_pose7[:3], device=self.robot.device, dtype=self.robot.data.joint_pos.dtype).unsqueeze(0)
        desired_quat_w = torch.tensor(desired_pose7[3:7], device=self.robot.device, dtype=self.robot.data.joint_pos.dtype).unsqueeze(0)
        desired_pos_b, desired_quat_b = math_utils.subtract_frame_transforms(root_pos, root_quat, desired_pos_w, desired_quat_w)
        target_pose_b = np.eye(4, dtype=np.float64)
        target_pose_b[:3, :3] = _quat_to_matrix_wxyz(desired_quat_b[0].detach().cpu().numpy().astype(np.float64))
        target_pose_b[:3, 3] = desired_pos_b[0].detach().cpu().numpy().astype(np.float64)
        current_q = self.robot.data.joint_pos[0, self.right_arm_ids].detach().cpu().numpy().astype(np.float64)
        solved_q = self.ik_solver.solve_ik(target_pose_b, current_q_desired=current_q)
        solved_q = np.clip(solved_q, self.right_arm_lows, self.right_arm_highs)
        max_delta = self.panel.max_joint_speed_rad_s * self.sim_dt
        q_target = current_q + np.clip(solved_q - current_q, -max_delta, max_delta)
        self._apply_right_arm_q(q_target)
        self._publish_right_arm_q(q_target)

    def _apply_jog(self, dt: float) -> None:
        if bool(args_cli.teleop_publish) and not self.robot_started:
            return
        if not self.panel.active:
            return
        transform = self.desired_hand_world.copy()
        rot = transform[:3, :3]
        pos_delta_local = np.zeros(3, dtype=np.float64)
        rot_delta = np.eye(3, dtype=np.float64)
        for key in list(self.panel.active):
            sign = 1.0 if key.endswith("+") else -1.0
            axis_name = key[:-1]
            if axis_name in ("x", "y", "z"):
                axis = {"x": 0, "y": 1, "z": 2}[axis_name]
                pos_delta_local[axis] += sign * self.panel.jog_linear_speed * dt
            else:
                axis = {"rx": 0, "ry": 1, "rz": 2}[axis_name]
                angle = sign * np.deg2rad(self.panel.jog_angular_speed_deg) * dt
                rot_delta = rot_delta @ _rotation_axis(axis, angle)
        transform[:3, 3] = transform[:3, 3] + rot @ pos_delta_local
        transform[:3, :3] = rot @ rot_delta

        offset = transform[:3, 3] - self.initial_hand_world[:3, 3]
        radius = float(np.linalg.norm(offset))
        max_radius = max(float(args_cli.max_hand_radius_m), 0.02)
        if radius > max_radius:
            transform[:3, 3] = self.initial_hand_world[:3, 3] + offset / radius * max_radius
        transform[2, 3] = float(np.clip(transform[2, 3], float(args_cli.min_hand_z), float(args_cli.max_hand_z)))
        self.desired_hand_world = transform

    def _make_session_dir(self) -> Path:
        if self.session_dir is not None:
            return self.session_dir
        root = Path(args_cli.dataset_root).expanduser().resolve()
        root.mkdir(parents=True, exist_ok=True)
        self.session_dir = root / ("iphone_handbase_calib_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
        (self.session_dir / "episodes").mkdir(parents=True, exist_ok=False)
        (self.session_dir / "metadata.json").write_text(
            json.dumps(
                {
                    "dataset_format": "iphone_handbase_calibration_v1",
                    "created_at": datetime.now().isoformat(timespec="seconds"),
                    "right_hand_body": self.right_hand_body_name,
                    "pose_source": "record3d_iphone",
                    "pose_endpoint": f"{args_cli.pose_host}:{args_cli.pose_port}",
                    "robot_state_endpoint": f"{args_cli.robot_state_host}:{args_cli.robot_state_port}",
                    "sampling": "one pose pair per Capture Point click",
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        return self.session_dir

    def _start_recording(self) -> None:
        if self.recording:
            self.panel.update_status("A calibration session is already active.")
            return
        pose_response = self.pose_client.request("latest")
        state_response = self.robot_state_client.request("latest")
        pose_latest = pose_response.get("latest") if pose_response and pose_response.get("ok") else None
        state_latest = state_response.get("latest") if state_response and state_response.get("ok") else None
        if not pose_latest or not pose_latest.get("ready", False) or not pose_latest.get("streaming", False):
            self.panel.update_status("Cannot start session: Record3D is not streaming pose frames.")
            return
        if not state_latest or not state_latest.get("ready", False):
            self.panel.update_status("Cannot start session: no valid actual /joint_states feedback.")
            return
        try:
            actual_hand, _, _ = self._actual_hand_from_joint_state(state_latest)
        except ValueError as exc:
            self.panel.update_status(f"Cannot start session: {exc}")
            return
        raw_pose = np.asarray(
            pose_latest.get("relative_pose", pose_latest.get("pose")), dtype=np.float64
        ).reshape(4, 4)
        self.latest_pose_sample = pose_latest
        self.latest_raw_pose = raw_pose
        if not self.calibration_loaded:
            self.iphone_preview_active = True
        self._align_iphone_visual(actual_hand, raw_pose)
        session_dir = self._make_session_dir()
        self.episode = EpisodeBuffer(
            session_dir=session_dir,
            rows=[],
            raw_poses=[],
            iphone_world_poses=[],
            hand_world_poses=[],
            hand_relative_poses=[],
            joints=[],
            events=[{"event": "start_session", "time": time.time()}],
            start_hand_world=np.eye(4, dtype=np.float64),
        )
        self.recording = True
        mode = "calibrated" if self.calibration_loaded else "raw iPhone axes (identity extrinsic)"
        self.panel.update_status(
            f"Session started with {mode}. Move, settle, then click Capture Point: {session_dir}"
        )

    def _end_recording_if_needed(self) -> None:
        if self.recording:
            self._end_recording()

    def _end_recording(self) -> None:
        episode = self.episode
        if episode is None or len(episode.rows) < 2:
            self.panel.update_status("Need at least two captured points before saving; the session remains active.")
            return
        self.recording = False
        self.episode = None
        episode.events.append({"event": "save_session", "time": time.time(), "samples": len(episode.rows)})
        episode_dir = self._save_episode(episode)
        self.panel.update_status(f"Saved {len(episode.rows)} calibration points: {episode_dir}")

    def _save_episode(self, episode: EpisodeBuffer) -> Path:
        episodes_root = episode.session_dir / "episodes"
        existing = sorted(p for p in episodes_root.glob("episode_*") if p.is_dir())
        episode_dir = episodes_root / f"episode_{len(existing):03d}"
        episode_dir.mkdir(parents=False, exist_ok=False)
        raw = np.stack(episode.raw_poses, axis=0)
        iphone_world = np.stack(episode.iphone_world_poses, axis=0)
        hand_world = np.stack(episode.hand_world_poses, axis=0)
        hand_rel = np.stack(episode.hand_relative_poses, axis=0)
        joints = np.stack(episode.joints, axis=0)
        np.save(episode_dir / "raw_camera_poses.npy", raw)
        np.save(episode_dir / "iphone_arkit_world_poses.npy", iphone_world)
        np.save(episode_dir / "hand_base_world_poses.npy", hand_world)
        np.save(episode_dir / "hand_base_relative_poses.npy", hand_rel)
        np.save(episode_dir / "joints.npy", joints)
        rows = []
        for idx, row in enumerate(episode.rows):
            out = dict(row)
            for prefix, pose in (
                ("raw_camera_pose", raw[idx]),
                ("iphone_arkit_world_pose", iphone_world[idx]),
                ("hand_base_world_pose", hand_world[idx]),
                ("hand_base_relative_pose", hand_rel[idx]),
            ):
                for k, value in enumerate(pose.reshape(-1)):
                    out[f"{prefix}_{k}"] = float(value)
            rows.append(out)
        fieldnames = list(rows[0].keys())
        with (episode_dir / "samples.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        with (episode_dir / "events.jsonl").open("w", encoding="utf-8") as f:
            for event in episode.events:
                f.write(json.dumps(event) + "\n")
        (episode_dir / "episode_info.json").write_text(
            json.dumps({"sample_count": len(rows)}, indent=2) + "\n",
            encoding="utf-8",
        )
        return episode_dir

    def _actual_hand_from_joint_state(self, latest: dict) -> tuple[np.ndarray, np.ndarray, float]:
        names = [str(name) for name in latest.get("names", [])]
        positions = latest.get("positions", [])
        velocities = latest.get("velocities", [])
        if len(names) != len(positions):
            raise ValueError("Joint-state names and positions have different lengths.")
        position_by_name = {name: float(value) for name, value in zip(names, positions, strict=True)}
        velocity_by_name = {
            name: float(velocities[index]) if index < len(velocities) else 0.0
            for index, name in enumerate(names)
        }
        missing = [name for name in self.right_arm_names if name not in position_by_name]
        if missing:
            raise ValueError(f"Actual joint feedback is missing: {missing}")
        q = np.asarray([position_by_name[name] for name in self.right_arm_names], dtype=np.float64)
        if not np.all(np.isfinite(q)):
            raise ValueError("Actual joint feedback contains non-finite positions.")
        speeds = np.asarray([abs(velocity_by_name[name]) for name in self.right_arm_names], dtype=np.float64)
        if not np.all(np.isfinite(speeds)):
            raise ValueError("Actual joint feedback contains non-finite velocities.")
        max_speed = float(np.max(speeds))
        root_pose = self.robot.data.root_link_pose_w[0, :7].detach().cpu().numpy().astype(np.float64)
        hand_world = _pose7_to_matrix(root_pose) @ self.ik_solver.forward_kinematics(q)
        return hand_world, q, max_speed

    def _reject_capture(self, reason: str) -> None:
        count = len(self.episode.rows) if self.episode is not None else 0
        message = f"Capture rejected: {reason}; collected points={count}"
        print(f"[CALIB] {message}", flush=True)
        self.panel.update_status(message)

    def _record_sample(self) -> None:
        if not self.recording or self.episode is None:
            self._reject_capture("start a calibration session first")
            return
        pose_latest = self.latest_pose_sample
        robot_latest = self.latest_robot_sample
        if not pose_latest or not pose_latest.get("ready", False) or not pose_latest.get("success", False):
            self._reject_capture("the latest iPhone pose is not valid")
            return
        if not robot_latest or not robot_latest.get("ready", False):
            self._reject_capture("actual /joint_states feedback is unavailable")
            return
        if self.panel.active:
            self._reject_capture("release the jog button and let the robot settle")
            return

        if not self.episode.rows:
            reset_response = self.pose_client.request("reset")
            if not reset_response or not reset_response.get("ok", False):
                self._reject_capture("could not reset the iPhone pose reference")
                return
            pose_latest = reset_response.get("latest")
            self.latest_pose_sample = pose_latest

        now = time.monotonic()
        pose_time = float(pose_latest.get("capture_time_monotonic", pose_latest.get("capture_time", 0.0)))
        robot_time = float(robot_latest.get("receive_time_monotonic", 0.0))
        pose_age_ms = (now - pose_time) * 1000.0
        robot_age_ms = (now - robot_time) * 1000.0
        pair_skew_ms = abs(pose_time - robot_time) * 1000.0
        max_age_ms = float(args_cli.max_sample_age_ms)
        if pose_age_ms < 0.0 or pose_age_ms > max_age_ms:
            self._reject_capture(f"iPhone pose age is {pose_age_ms:.1f} ms")
            return
        if robot_age_ms < 0.0 or robot_age_ms > max_age_ms:
            self._reject_capture(f"actual joint age is {robot_age_ms:.1f} ms")
            return
        if pair_skew_ms > float(args_cli.max_pair_skew_ms):
            self._reject_capture(f"pose-pair skew is {pair_skew_ms:.1f} ms")
            return

        try:
            hand_world, q, max_joint_speed = self._actual_hand_from_joint_state(robot_latest)
        except ValueError as exc:
            self._reject_capture(str(exc))
            return
        if max_joint_speed > float(args_cli.max_capture_joint_speed_rad_s):
            self._reject_capture(f"joint speed is {max_joint_speed:.3f} rad/s")
            return

        raw_pose = np.asarray(pose_latest.get("relative_pose", pose_latest.get("pose")), dtype=np.float64).reshape(4, 4)
        iphone_world = np.asarray(pose_latest.get("absolute_pose"), dtype=np.float64).reshape(4, 4)
        if not self.episode.rows:
            self.episode.start_hand_world = hand_world.copy()
            self.latest_raw_pose = raw_pose
            self._align_iphone_visual(hand_world, raw_pose)
        hand_rel = _rigid_inverse(self.episode.start_hand_world) @ hand_world
        self.episode.raw_poses.append(raw_pose)
        self.episode.iphone_world_poses.append(iphone_world)
        self.episode.hand_world_poses.append(hand_world)
        self.episode.hand_relative_poses.append(hand_rel)
        self.episode.joints.append(q)
        self.episode.rows.append(
            {
                "sample_index": len(self.episode.rows),
                "click_time": time.time(),
                "click_time_monotonic": now,
                "iphone_capture_time_monotonic": pose_time,
                "robot_receive_time_monotonic": robot_time,
                "iphone_age_ms": pose_age_ms,
                "robot_age_ms": robot_age_ms,
                "pair_skew_ms": pair_skew_ms,
                "iphone_frame_index": int(pose_latest.get("frame_index", -1)),
                "iphone_success": bool(pose_latest.get("success", False)),
                "max_actual_joint_speed_rad_s": max_joint_speed,
            }
        )
        count = len(self.episode.rows)
        print(
            f"[CALIB] accepted point={count} iphone_frame={pose_latest.get('frame_index', -1)} "
            f"pair_skew_ms={pair_skew_ms:.1f}",
            flush=True,
        )
        self.panel.update_status(f"Captured point {count}; pair skew {pair_skew_ms:.1f} ms.")

    def _start_compute(self) -> None:
        if self.compute_thread is not None and self.compute_thread.is_alive():
            self.panel.update_status("Calibration computation is already running.")
            return
        if self.session_dir is None:
            self.panel.update_status("No dataset session exists yet.")
            return
        if self.recording:
            self.panel.update_status("Save the active calibration session before computing calibration.")
            return
        dexumi_python = Path(args_cli.dexumi_python).expanduser().resolve()
        dexumi_env = os.environ.copy()
        dexumi_env.pop("PYTHONHOME", None)
        dexumi_env.pop("PYTHONPATH", None)
        dexumi_env["PYTHONNOUSERSITE"] = "1"
        if dexumi_python.parent.name == "bin":
            dexumi_prefix = dexumi_python.parent.parent
            dexumi_env["CONDA_PREFIX"] = str(dexumi_prefix)
            dexumi_env["CONDA_DEFAULT_ENV"] = dexumi_prefix.name
            dexumi_env["PATH"] = str(dexumi_python.parent) + os.pathsep + dexumi_env.get("PATH", "")
            dexumi_env["LD_LIBRARY_PATH"] = str(dexumi_prefix / "lib")
        cmd = [
            str(dexumi_python),
            str(Path(args_cli.compute_script).expanduser().resolve()),
            "--dataset",
            str(self.session_dir),
            "--output",
            str(Path(args_cli.calibration_json).expanduser().resolve()),
            "--sensor-name",
            "record3d_iphone",
        ]
        preflight_cmd = [
            str(dexumi_python),
            "-c",
            "import sys; print(sys.executable); import scipy; print(scipy.__version__)",
        ]

        def _run() -> None:
            self.compute_status = f"Calibration computation running with {dexumi_python}."
            try:
                preflight = subprocess.run(preflight_cmd, check=False, capture_output=True, text=True, env=dexumi_env)
                if preflight.returncode != 0:
                    self.compute_status = (
                        f"Calibration computation failed preflight with {dexumi_python}: "
                        + (preflight.stderr.strip() or preflight.stdout.strip())[-500:]
                    )
                    return
                completed = subprocess.run(cmd, check=False, capture_output=True, text=True, env=dexumi_env)
                if completed.returncode == 0:
                    self.compute_status = "Calibration computation finished: " + str(args_cli.calibration_json)
                else:
                    self.compute_status = (
                        f"Calibration computation failed ({completed.returncode}) with {dexumi_python}: "
                        + (completed.stderr.strip() or completed.stdout.strip())[-500:]
                    )
            except Exception as exc:
                self.compute_status = f"Calibration computation failed with {dexumi_python}: {exc}"

        self.compute_thread = threading.Thread(target=_run, name="iphone-calibration-compute", daemon=True)
        self.compute_thread.start()

    def _load_calibration(self) -> None:
        path = Path(args_cli.calibration_json).expanduser().resolve()
        if not path.exists():
            self.panel.update_status(f"Calibration JSON not found: {path}")
            return
        data = json.loads(path.read_text(encoding="utf-8"))
        matrix = data.get("camera_from_hand_matrix")
        if matrix is None:
            self.panel.update_status(f"Calibration JSON has no camera_from_hand_matrix: {path}")
            return
        if self.latest_actual_hand_world is None:
            self.panel.update_status("Cannot align calibration: actual wrist feedback is unavailable.")
            return
        self.calibration_matrix = np.asarray(matrix, dtype=np.float64).reshape(4, 4)
        actual = self.latest_actual_hand_world
        self.calibration_loaded = True
        self.iphone_preview_active = True
        self._align_iphone_visual(actual, self.latest_raw_pose)
        _set_xform_pose_wxyz(
            self.iphone_predicted_wrist_axes,
            actual[:3, 3],
            _matrix_to_quat_wxyz(actual[:3, :3]),
        )
        self.panel.update_status(f"Loaded calibration and aligned iPhone prediction to actual wrist: {path}")

    def _iphone_wrist_relative(self, raw_pose: np.ndarray) -> np.ndarray:
        if self.calibration_loaded and self.calibration_matrix is not None:
            return _rigid_inverse(self.calibration_matrix) @ raw_pose @ self.calibration_matrix
        return raw_pose

    def _align_iphone_visual(self, actual_hand: np.ndarray, raw_pose: np.ndarray) -> None:
        wrist_relative = self._iphone_wrist_relative(raw_pose)
        self.calibrated_visual_origin_world_from_hand0 = actual_hand @ _rigid_inverse(wrist_relative)

    def _iphone_live_status(self, latest: dict | None) -> str:
        if latest is None:
            return self.pose_client.status
        if latest.get("ready", False) and latest.get("streaming", False):
            age_ms = (time.monotonic() - float(latest.get("capture_time_monotonic", 0.0))) * 1000.0
            tracking = "STREAMING" if latest.get("success", False) else "STREAMING / FRAME REJECTED"
            return f"iPhone: {tracking} frame={latest.get('frame_index', -1)} age={age_ms:.1f} ms"
        if latest.get("streaming", False):
            return "iPhone: RGBD STREAMING / POSE UNAVAILABLE — " + str(latest.get("error", "unknown error"))
        if latest.get("device_connected", False):
            return "iPhone: CONNECTED / WAITING FOR FRAMES — enable USB Streaming Mode and press Record"
        error = latest.get("error")
        return f"iPhone: NOT READY{(' — ' + str(error)) if error else ''}"

    def _update_visuals(self) -> None:
        sim_wrist = self._sim_hand_world_matrix()
        _set_xform_pose_wxyz(
            self.sim_wrist_axes, sim_wrist[:3, 3], _matrix_to_quat_wxyz(sim_wrist[:3, :3])
        )
        if self.latest_actual_hand_world is not None:
            actual = self.latest_actual_hand_world
            _set_xform_pose_wxyz(
                self.actual_wrist_axes, actual[:3, 3], _matrix_to_quat_wxyz(actual[:3, :3])
            )
        if self.calibration_loaded or self.iphone_preview_active:
            wrist_relative = self._iphone_wrist_relative(self.latest_raw_pose)
            calibrated_world = self.calibrated_visual_origin_world_from_hand0 @ wrist_relative
            _set_xform_pose_wxyz(
                self.iphone_predicted_wrist_axes,
                calibrated_world[:3, 3],
                _matrix_to_quat_wxyz(calibrated_world[:3, :3]),
            )
        _set_prim_visibility(self.sim_wrist_axes, self.panel.axis_visibility["sim"])
        _set_prim_visibility(
            self.actual_wrist_axes,
            self.panel.axis_visibility["actual"] and self.latest_actual_hand_world is not None,
        )
        _set_prim_visibility(
            self.iphone_predicted_wrist_axes,
            self.panel.axis_visibility["iphone"] and (self.calibration_loaded or self.iphone_preview_active),
        )

    def _consume_panel_requests(self) -> None:
        if self.panel.start_robot_requested:
            self.panel.start_robot_requested = False
            self._safe_init_zero_mid_initial()
        if self.panel.zero_robot_requested:
            self.panel.zero_robot_requested = False
            self._safe_zero_robot()
        if self.panel.start_record_requested:
            self.panel.start_record_requested = False
            self._start_recording()
        if self.panel.end_record_requested:
            self.panel.end_record_requested = False
            self._end_recording()
        if self.panel.compute_requested:
            self.panel.compute_requested = False
            self._start_compute()
        if self.panel.load_calibration_requested:
            self.panel.load_calibration_requested = False
            self._load_calibration()

    def run(self) -> None:
        last_time = time.perf_counter()
        last_publish = 0.0
        try:
            while simulation_app.is_running():
                now = time.perf_counter()
                dt = min(max(now - last_time, self.sim_dt), 0.05)
                last_time = now
                self._consume_panel_requests()
                self._apply_jog(dt)
                self._solve_and_apply_desired_pose()

                pose_response = self.pose_client.request("latest")
                pose_latest = pose_response.get("latest") if pose_response and pose_response.get("ok") else None
                if pose_latest is not None:
                    self.latest_pose_sample = pose_latest
                    pose_values = pose_latest.get("relative_pose", pose_latest.get("pose"))
                    if pose_values:
                        self.latest_raw_pose = np.asarray(pose_values, dtype=np.float64).reshape(4, 4)

                state_response = self.robot_state_client.request("latest")
                robot_latest = state_response.get("latest") if state_response and state_response.get("ok") else None
                if robot_latest is not None:
                    self.latest_robot_sample = robot_latest
                    try:
                        actual_hand, actual_q, _ = self._actual_hand_from_joint_state(robot_latest)
                        self.latest_actual_hand_world = actual_hand
                        self.latest_actual_q = actual_q
                    except ValueError:
                        self.latest_actual_hand_world = None
                        self.latest_actual_q = None

                if self.panel.capture_point_requested:
                    self.panel.capture_point_requested = False
                    self._record_sample()

                publish_period = 1.0 / max(float(args_cli.teleop_publish_rate_hz), 1e-3)
                if args_cli.teleop_publish and self.robot_started and time.time() - last_publish >= publish_period:
                    self._publish_right_arm_q(self.current_q_target)
                    last_publish = time.time()

                self._update_visuals()
                self.panel.update_recording(self.recording, len(self.episode.rows) if self.episode else 0)
                status = self.robot_status + "\n" + self._iphone_live_status(pose_latest) + "\n" + self.robot_state_client.status
                if self.compute_status:
                    status += "\n" + self.compute_status
                self.panel.update_live_status(status)

                self.scene.write_data_to_sim()
                self.sim.step()
                self.scene.update(self.sim_dt)
        finally:
            self._end_recording_if_needed()
            self.close()


def main() -> None:
    if int(args_cli.num_envs) != 1:
        raise ValueError("This calibration UI supports only --num_envs=1.")
    sim_cfg = sim_utils.SimulationCfg(device=args_cli.device)
    sim = sim_utils.SimulationContext(sim_cfg)
    sim.set_camera_view(args_cli.camera_eye, args_cli.camera_lookat)
    scene_cfg = OpenArmD405CalibrationSceneCfg(num_envs=args_cli.num_envs, env_spacing=2.0)
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    app = OpenArmD405HandbaseCalibrationApp(sim, scene)
    app.run()


if __name__ == "__main__":
    main()
    simulation_app.close()
