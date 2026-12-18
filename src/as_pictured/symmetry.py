"""Nearest equivalent rotations in an asset's local stable frame."""
import numpy as np
from scipy.spatial.transform import Rotation


def _axis(value):
    if isinstance(value, str) and value in ("x", "y", "z"):
        return np.eye(3)["xyz".index(value)]
    axis = np.asarray(value, dtype=float)
    if axis.shape != (3,) or not np.isfinite(axis).all() or not np.linalg.norm(axis):
        raise ValueError("Expected x, y, z or a nonzero finite axis vector")
    return axis / np.linalg.norm(axis)


def _closure(generators):
    """Enumerate finite products once, including identity and inverses."""
    group = [Rotation.identity()]
    seen = [group[0].as_quat()]
    for element in group:
        for gen in generators:
            candidate = element * gen
            q = candidate.as_quat()
            # q and -q represent the same rotation.
            if np.max(np.abs(seen @ q)) > 1 - 1e-12:
                continue
            seen.append(q)
            group.append(candidate)
            if len(group) > 720:
                raise ValueError("Discrete symmetries did not close within 720 rotations. Check axes and angles.")
    return Rotation.concatenate(group)


class Symmetry:
    def __init__(self, rules):
        self.axis = self.flip = None
        self.full = False
        generators = []
        for rule in rules:
            if not isinstance(rule, dict) or rule.keys() != {"axis", "angle_deg"}:
                raise ValueError("Each symmetry needs axis and angle_deg")
            axis = _axis(rule["axis"])
            angle = rule["angle_deg"]
            if angle == "free":
                if self.axis is not None and np.linalg.norm(np.cross(axis, self.axis)) > 1e-10:
                    self.full = True
                self.axis = axis
            else:
                if type(angle) not in (float, int) or not 0 < angle <= 360:
                    raise ValueError("Expected angle_deg in (0, 360] or 'free'")
                generators.append(Rotation.from_rotvec(axis * np.deg2rad(angle)))
        if self.axis is None:
            self.inverse = _closure(generators).inv()
            return
        for gen in generators:
            mapped = gen.apply(self.axis)
            if np.linalg.norm(np.cross(mapped, self.axis)) > 1e-10:
                # Conjugation gives free rotation about a second axis, generating SO(3).
                self.full = True
            elif mapped @ self.axis < 0:
                self.flip = gen.inv()

    def residual(self, matrices):
        """Return (G S)^-1 A for the S closest to G^-1 A, for each pair."""
        if self.full:
            return np.broadcast_to(np.eye(3), matrices.shape)
        rel = Rotation.from_matrix(matrices.reshape(-1, 3, 3))
        if self.axis is None:
            best = rel.reduce(left=self.inverse)
        else:
            if self.flip is not None:
                reverse = rel.apply(self.axis) @ self.axis < 0
                if reverse.any():
                    rel[reverse] = self.flip * rel[reverse]
            # Project the relative quaternion onto the circle of rotations about the axis.
            twist = rel.as_quat()
            twist[:, :3] = (twist[:, :3] @ self.axis)[:, None] * self.axis
            # Antiparallel axes are 180 degrees apart for every twist.
            twist[np.linalg.norm(twist, axis=1) < 1e-12] = [0, 0, 0, 1]
            best = Rotation.from_quat(twist).inv() * rel
        return best.as_matrix().reshape(matrices.shape)
