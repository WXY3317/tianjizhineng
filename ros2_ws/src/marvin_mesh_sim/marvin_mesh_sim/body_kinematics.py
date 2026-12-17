# 离线六轴 Luna 躯干正逆解：以 BD_J1 旋转中心为固定基座 body_base，末端为 BD_J6。
# 几何模型来自 config/luna_body.Cord，与 marvin_mesh_hands.urdf 保持一致；仅计算目标关节角，不下发硬件指令。
"""Offline six-axis Luna torso FK/IK. Lengths: mm; public joint angles: degrees.

B (body_base) is fixed at the BD_J1 pivot, with axes parallel to the parent AGV frame.
E is BD_J6 after joint 6 rotation, before the BD_J6 -> BD_FL mounting transform.
Geometry and positive joint directions follow CordDef.Cord and ICBase.cpp, not SkyeBody.
This module computes joint targets only; it never sends motion commands.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Optional
import re

import numpy as np
from scipy.optimize import least_squares, minimize
from scipy.spatial.transform import Rotation
import yaml


BODY_FRAME = "body_base"

# J3/J4 signed bounds come from body.yaml / controller config.
_CAPS_DEG = ((-11.0, 11.0), (-50.0, 80.0), None, None,
             (-30.0, 30.0), (-170.0, 170.0))
_DEFAULT_CORD = Path(__file__).resolve().parent.parent / "config" / "luna_body.Cord"
_SDK_BASE_TO_ARM_J1_MM = 158.6


def _resolve_cord(cord_path=None):
    if cord_path is not None:
        return Path(cord_path)
    if _DEFAULT_CORD.is_file():
        return _DEFAULT_CORD
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("marvin_mesh_sim")) / "config" / "luna_body.Cord"


def _array(value, shape, name):
    value = np.asarray(value, dtype=float)
    if value.shape != shape or not np.all(np.isfinite(value)):
        raise ValueError(f"{name} must be finite and have shape {shape}")
    return value.copy()


def _pose(value):
    value = _array(value, (4, 4), "target_pose")
    r = value[:3, :3]
    if (not np.allclose(value[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-7, rtol=0)
            or not np.isclose(np.linalg.det(r), 1, atol=1e-7, rtol=0)):
        raise ValueError("target_pose must be a rigid 4x4 transform with a proper rotation")
    return value


def pose_error(actual, target):
    """Return (position error in mm, orientation error in degrees)."""
    actual, target = _pose(actual), _pose(target)
    position = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
    rotation = Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3])
    return position, float(np.rad2deg(np.linalg.norm(rotation.as_rotvec())))


def _load_chain(path):
    """Read x-axis, z-axis, translation triples exactly as ICBase::FX_OnLoadCord."""
    pattern = re.compile(
        r"<S,([^>]+)>:father is\s*<S,([^>]+)>\s*Set as\s*"
        r"<m3,([^>]+)>\s*<I,([^>]+)>")
    nodes = {}
    for name, parent, data, kind in pattern.findall(Path(path).read_text()):
        if name in nodes:
            raise ValueError(f"Duplicate coordinate: {name}")
        data = _array([float(x.strip()) for x in data.split(",")], (9,), name)
        x, z, p = data.reshape(3, 3)
        if np.linalg.norm(z) < 1e-10 or np.linalg.norm(x) < 1e-10:
            raise ValueError(f"Invalid coordinate axes: {name}")
        x, z = x / np.linalg.norm(x), z / np.linalg.norm(z)
        y = np.cross(z, x)
        if np.linalg.norm(y) < 1e-10:
            raise ValueError(f"Parallel coordinate axes: {name}")
        y /= np.linalg.norm(y)
        x = np.cross(y, z)
        transform = np.eye(4)
        transform[:3, :3] = np.column_stack((x, y, z))
        transform[:3, 3] = p
        nodes[name] = (parent, transform, int(kind))

    names = [f"BD_J{i}" for i in range(1, 7)]
    parent = "AGV"
    chain = []
    for name in names:
        if name not in nodes:
            raise ValueError(f"Missing coordinate: {name}")
        actual_parent, transform, kind = nodes[name]
        if actual_parent != parent or kind != 0:
            raise ValueError(f"Expected revolute {name} under {parent}")
        chain.append(transform.copy())
        parent = name

    # AGV -> B is translation only: B axes stay parallel to AGV. Remove the
    # fixed AGV -> J1 translation but retain J1's installed rotation axes.
    agv_to_base = np.eye(4)
    agv_to_base[:3, 3] = chain[0][:3, 3]
    chain[0][:3, 3] = 0
    mounts = {}
    for arm, joint in ((0, "LA_J1"), (1, "RA_J1")):
        if nodes.get("BD_FL", (None,))[0] == "BD_J6" and nodes.get(joint, (None,))[0] == "BD_FL":
            joint_to_sdk_base = np.eye(4)
            joint_to_sdk_base[2, 3] = -_SDK_BASE_TO_ARM_J1_MM
            mounts[arm] = nodes["BD_FL"][1] @ nodes[joint][1] @ joint_to_sdk_base
    return tuple(chain), agv_to_base, mounts


@dataclass(frozen=True)
class BodyIKResult:
    success: bool
    joints_deg: Optional[list]
    position_error_mm: float
    orientation_error_deg: Optional[float]
    reference_distance_deg: Optional[float]
    attempts: int
    message: str


class LunaBodyKinematics:
    """Six-axis torso model with explicit signed limits.

    joint_limits_deg: six [LimitNeg, LimitPos] pairs in SDK joint order, or None
    for feedback-only FK (inverse is then disabled). When apply_caps=True, supplied
    limit pairs are intersected with J1 [-11, 11], J2 [-50, 80], J5 [-30, 30],
    and J6 [-170, 170] degrees.
    """

    def __init__(self, joint_limits_deg=None, cord_path=None, *, apply_caps=True):
        self._bounds_deg = None
        self._model_bounds_rad = None
        self._chain, self._agv_to_base, self._arm_mounts = _load_chain(
            _resolve_cord(cord_path))
        if joint_limits_deg is None:
            return
        bounds = _array(joint_limits_deg, (6, 2), "joint_limits_deg")
        if np.any(bounds[:, 0] >= bounds[:, 1]):
            raise ValueError("Every joint lower limit must be less than its upper limit")
        if apply_caps:
            for i, cap in enumerate(_CAPS_DEG):
                if cap is not None:
                    bounds[i, 0] = max(bounds[i, 0], cap[0])
                    bounds[i, 1] = min(bounds[i, 1], cap[1])
            if np.any(bounds[:, 0] >= bounds[:, 1]):
                raise ValueError("Controller limits and user caps have no usable intersection")
        self._bounds_deg = bounds

    @property
    def joint_limits_deg(self):
        return None if self._bounds_deg is None else self._bounds_deg.tolist()

    @property
    def joint_limits_rad(self):
        return None if self._bounds_deg is None else np.deg2rad(self._bounds_deg).tolist()

    @property
    def agv_to_base(self):
        """Fixed T_AGV_B (mm). T_B_E = inverse(T_AGV_B) @ T_AGV_E."""
        return self._agv_to_base.tolist()

    @classmethod
    def from_model(cls, model_root, *, apply_caps=True):
        """Load torso limits from config/body.yaml and geometry from config/luna_body.Cord."""
        model = Path(model_root)
        config = yaml.safe_load((model / "config" / "body.yaml").read_text())
        torso = [j for j in config["joints"] if j.get("group") == "torso"]
        if len(torso) != 6:
            raise ValueError("body.yaml must define exactly six torso joints")
        limits_rad = np.array([j["range"] for j in torso], dtype=float)
        limits_deg = np.degrees(limits_rad).tolist()
        cord = model / "config" / "luna_body.Cord"
        instance = cls(limits_deg, cord if cord.is_file() else None, apply_caps=apply_caps)
        instance._model_bounds_rad = limits_rad
        return instance

    def _fk(self, radians):
        transform = np.eye(4)
        for fixed, angle in zip(self._chain, radians):
            transform = transform @ fixed
            c, s = np.cos(angle), np.sin(angle)
            rotation = np.array([[c, -s, 0, 0], [s, c, 0, 0],
                                 [0, 0, 1, 0], [0, 0, 0, 1]])
            transform = transform @ rotation
        return transform

    def forward(self, joints_deg):
        """Return T_B_BD_J6, a nested-list 4x4 matrix, in mm."""
        q = _array(joints_deg, (6,), "joints_deg")
        return self._fk(np.deg2rad(q)).tolist()

    def fk_rad(self, joints_rad):
        """Return T_body_base_BD_J6 as a 4x4 numpy array in meters."""
        q = _array(joints_rad, (6,), "joints_rad")
        pose = self._fk(q)
        pose[:3, 3] *= 0.001
        return pose

    def arm_bases_in_body(self, joints_deg):
        """T_body_base_SDK_base for each arm, in mm, from measured torso angles."""
        if len(self._arm_mounts) != 2:
            raise ValueError("Arm mounting frames are missing from the Cord model")
        q = _array(joints_deg, (6,), "joints_deg")
        body_tip = self._fk(np.deg2rad(q))
        return [(body_tip @ self._arm_mounts[arm]).tolist() for arm in (0, 1)]

    def inverse(self, target_pose, reference_joints_deg, *, position_only=False,
                position_tolerance_mm=0.1, orientation_tolerance_deg=0.01,
                max_joint_delta_deg=None, max_nfev=300, checkpoint=None,
                local_only=False, seed_joints_deg=None):
        """Solve in body_base, selecting the nearest feasible candidate to reference."""
        if self._bounds_deg is None:
            raise ValueError("Controller joint limits are required for torso IK")
        if checkpoint:
            checkpoint()
        ref_deg = _array(reference_joints_deg, (6,), "reference_joints_deg")
        if (not np.isfinite(position_tolerance_mm) or position_tolerance_mm <= 0
                or not np.isfinite(orientation_tolerance_deg) or orientation_tolerance_deg <= 0):
            raise ValueError("Pose tolerances must be positive and finite")
        if isinstance(max_nfev, bool) or not isinstance(max_nfev, int) or max_nfev < 1:
            raise ValueError("max_nfev must be a positive integer")
        target = np.asarray(target_pose, dtype=float)
        if position_only and target.shape == (3,):
            position = _array(target, (3,), "target_position")
            target_rotation = None
        else:
            target = _pose(target)
            position = target[:3, 3]
            target_rotation = None if position_only else target[:3, :3]

        ref = np.deg2rad(ref_deg)
        bounds_deg = self._bounds_deg.copy()
        if max_joint_delta_deg is not None:
            delta = np.asarray(max_joint_delta_deg, dtype=float)
            if delta.shape == ():
                delta = np.full(6, float(delta))
            delta = _array(delta, (6,), "max_joint_delta_deg")
            if np.any(delta <= 0):
                raise ValueError("max_joint_delta_deg must be positive")
            bounds_deg[:, 0] = np.maximum(bounds_deg[:, 0], ref_deg - delta)
            bounds_deg[:, 1] = np.minimum(bounds_deg[:, 1], ref_deg + delta)
            if np.any(bounds_deg[:, 0] > bounds_deg[:, 1]):
                raise ValueError("Joint change bounds and joint limits have no intersection")
        bounds = np.deg2rad(bounds_deg)
        lo, hi = bounds.T

        def residual(q):
            if checkpoint:
                checkpoint()
            actual = self._fk(q)
            error = (actual[:3, 3] - position) / 1000.0
            if target_rotation is not None:
                rotation = Rotation.from_matrix(target_rotation.T @ actual[:3, :3]).as_rotvec()
                error = np.concatenate((error, rotation))
            return error

        def errors(q):
            r = residual(q)
            return (float(np.linalg.norm(r[:3]) * 1000),
                    None if target_rotation is None else float(np.rad2deg(np.linalg.norm(r[3:]))))

        def feasible(q):
            if not np.all(np.isfinite(q)) or np.any(q < lo) or np.any(q > hi):
                return False
            p, r = errors(q)
            return p <= position_tolerance_mm and (r is None or r <= orientation_tolerance_deg)

        def distance(q):
            return float(np.sum((q - ref) ** 2))

        def result(q, attempts, success):
            degrees = np.clip(np.rad2deg(q), bounds_deg[:, 0], bounds_deg[:, 1])
            if success:
                q = np.deg2rad(degrees)
                success = feasible(q)
            p, r = errors(q)
            return BodyIKResult(
                success, degrees.tolist() if success else None, p, r,
                float(np.rad2deg(np.sqrt(distance(q)))) if success else None, attempts,
                "Converged within pose tolerances and joint limits" if success else
                "No feasible solution found within the bounded search; check target, limits and geometry")

        if feasible(ref):
            return result(ref, 0, True)
        seed = np.clip(ref, lo, hi)
        if feasible(seed):
            return result(seed, 0, True)
        free = np.flatnonzero(hi > lo)
        if not len(free):
            return result(seed, 1, False)

        def expand(active):
            q = lo.copy()
            q[free] = active
            return q

        def active_residual(active):
            return residual(expand(active))

        seeds = [np.clip(np.deg2rad(_array(seed_joints_deg, (6,), "seed_joints_deg")), lo, hi)
                 if seed_joints_deg is not None else seed]
        if not local_only:
            for sign in (-1, 1):
                seeds.append(np.clip(seed + np.deg2rad([0, 20*sign, -40*sign, 20*sign, 0, 0]), lo, hi))
            for joint in (1, 2, 3):
                for sign in (-1, 1):
                    offset = np.zeros(6)
                    offset[joint] = np.deg2rad(30 * sign)
                    seeds.append(np.clip(seed + offset, lo, hi))
            seeds.append((lo + hi) / 2)
        candidates = []
        best, best_error = seed, float(np.linalg.norm(residual(seed)))
        tried = set()
        for seed in seeds:
            key = tuple(np.round(seed, 12))
            if key in tried:
                continue
            tried.add(key)
            solved = least_squares(active_residual, seed[free], bounds=(lo[free], hi[free]),
                                   max_nfev=max_nfev, ftol=1e-12, xtol=1e-12, gtol=1e-12)
            q = expand(solved.x)
            error = float(np.linalg.norm(residual(q)))
            if error < best_error:
                best, best_error = q, error
            if not feasible(q):
                continue
            candidates.append(q.copy())
            if local_only:
                break
            if len(residual(q)) > len(free):
                continue
            refined = minimize(lambda v: distance(expand(v)), q[free],
                               jac=lambda v: 2*(v-ref[free]), method="SLSQP",
                               bounds=list(zip(lo[free], hi[free])),
                               constraints={"type": "eq", "fun": active_residual},
                               options={"maxiter": max_nfev, "ftol": 1e-12})
            q_refined = expand(np.clip(refined.x, lo[free], hi[free]))
            if feasible(q_refined):
                candidates.append(q_refined.copy())
        if candidates:
            return result(min(candidates, key=distance), len(tried), True)
        return result(best, len(tried), False)

    def ik_rad(self, target_m, reference_rad, *, position_only=False, **kwargs):
        """Solve IK with SI units (meters / radians); raise ValueError on failure."""
        target = np.asarray(target_m, dtype=float)
        if position_only and target.shape == (3,):
            target_mm = _array(target, (3,), "target_position") * 1000.0
        else:
            target_mm = _pose(target).copy()
            target_mm[:3, 3] *= 1000.0
        ref_deg = np.rad2deg(_array(reference_rad, (6,), "reference_rad"))
        res = self.inverse(target_mm, ref_deg, position_only=position_only, **kwargs)
        if not res.success or res.joints_deg is None:
            detail = f"位置误差 {res.position_error_mm:.2f} mm"
            if res.orientation_error_deg is not None:
                detail += f"，姿态误差 {res.orientation_error_deg:.2f}°"
            raise ValueError(f"躯干逆解无可行解（{detail}），请检查目标位姿或关节限位")
        q_rad = np.deg2rad(res.joints_deg)
        if self._model_bounds_rad is not None:
            q_rad = np.clip(q_rad, self._model_bounds_rad[:, 0], self._model_bounds_rad[:, 1])
        return q_rad, res
