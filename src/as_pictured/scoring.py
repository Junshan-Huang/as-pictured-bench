"""Score private simulator poses in OrganizeIt's stable object frames."""
import json
from math import hypot
import tomllib
from dataclasses import dataclass
from statistics import mean

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from . import ROOT
from .sources.organizeit import HALF_YAW, SYMMETRIES, assets_for, scoring_policy
from .symmetry import Symmetry

CONFIG = tomllib.loads((ROOT / "configs/benchmark.toml").read_text())


def match_scores(seconds, qualities, limit):
    """Score a complete episode from task timestamps and frame qualities in [0, 1]."""
    t = np.asarray(seconds, dtype=float)
    q = np.asarray(qualities, dtype=float)
    if (t.ndim != 1 or not t.size or q.shape != t.shape or t[0] != 0 or
            not np.isfinite(t).all() or np.any(np.diff(t) <= 0) or
            not np.isfinite(limit) or limit <= 0 or (len(t) > 1 and t[-2] >= limit)):
        raise ValueError("Expected a trajectory from zero through exit or the first deadline sample")
    if not np.all((0 <= q) & (q <= 1)) or q[0] == 1:
        raise ValueError("Expected valid layout qualities and a nonzero initial gap")
    match = 100 * np.maximum(0, q - q[0]) / (1 - q[0])
    # A frame earns credit until the next one. Hold the terminal layout on early exit.
    durations = np.diff(np.minimum(t, limit), append=limit)
    final = float(match[-1])
    efficiency = float(np.sum(match * durations) / limit)
    return dict(final_match=final, efficiency_score=efficiency, aps=(final + efficiency) / 2)


def _angles(rel):
    tilt = np.degrees(np.arccos(rel[..., 2, 2].clip(-1, 1)))
    yaw = np.abs(np.degrees(np.arctan2(rel[..., 1, 0] - rel[..., 0, 1],
                                      rel[..., 0, 0] + rel[..., 1, 1])))
    angle = np.degrees(np.arccos(((np.trace(rel, axis1=-2, axis2=-1)-1)/2).clip(-1, 1)))
    return tilt, yaw, angle


@dataclass
class Report:
    success: bool
    timed_out: bool
    metrics: dict
    objects: dict


@dataclass(frozen=True)
class ContainerRule:
    """Test the content's centreline in an upright cylindrical container."""
    container: str
    axis_mm: list
    radius_mm: float
    rim_mm: float
    min_depth_mm: float

    def __post_init__(self):
        axis = np.asarray(self.axis_mm, dtype=float)
        if (axis.shape != (2, 3) or not np.isfinite(axis).all() or
                not np.isfinite([self.radius_mm, self.rim_mm, self.min_depth_mm]).all() or
                not (self.radius_mm > 0 and 0 < self.min_depth_mm <= self.rim_mm)):
            raise ValueError("Invalid container geometry")

    def contains(self, offset, rotation):
        # Both endpoints of the submerged segment must clear the side wall.
        a, b = self.axis_mm @ rotation.T + 1000 * offset
        if a[2] > b[2]:
            a, b = b, a
        if not 0 <= a[2] <= self.rim_mm - self.min_depth_mm:
            return False
        if b[2] > self.rim_mm:
            b = a + (b - a) * ((self.rim_mm - a[2]) / (b[2] - a[2]))
        return max(hypot(*a[:2]), hypot(*b[:2])) <= self.radius_mm


class Scorer:
    def __init__(self, items, assets, *, time_limit_s=None, max_width=0.14, policy=None):
        episode = CONFIG["episode"]
        self.limit = episode["time_limit_s"] if time_limit_s is None else time_limit_s
        self.open_width = max_width * episode["open_fraction"]
        self.settle = episode["settle_s"]
        self.since = None
        self.slots = [i["slot"] for i in items]
        keys = [i["asset_id"] for i in items]
        self.groups = [np.flatnonzero(np.array(keys) == key) for key in dict.fromkeys(keys)]
        self.pairs = np.nonzero(np.equal.outer(keys, keys))
        self.sensitive = np.array([assets[k]["yaw_sensitive"] for k in keys], dtype=bool)
        periods = [assets[k].get("yaw_period_deg", 360) for k in keys]
        if not set(periods) <= {180, 360}:
            raise ValueError("Expected an asset yaw period of 180 or 360 degrees")
        self.rules = {}
        self.symmetries = []
        self.half_turn = np.zeros(len(keys), dtype=bool)
        for key, ids in zip(dict.fromkeys(keys), self.groups, strict=True):
            asset = assets[key]
            rules = list(asset.get("symmetries", []))
            if asset.get("yaw_period_deg") == 180:
                rules.append(HALF_YAW)
            self.rules[key] = rules
            # Keep the original yaw-only formulas bit-exact for archived traces.
            if rules == [HALF_YAW]:
                self.half_turn[ids] = True
            elif rules:
                native = [] if asset["yaw_sensitive"] else [dict(axis="z", angle_deg="free")]
                self.symmetries.append((ids, Symmetry(native + rules)))
        self.stable = np.array([assets[k]["stable_rotation"] for k in keys])
        self.goal = np.array([i["transform"] for i in items], dtype=float)
        if not self.slots or len(set(self.slots)) != len(items) or self.limit <= 0:
            raise ValueError("Expected unique object slots and positive duration")
        self.policy = dict(profile="v1") if policy is None else policy
        if self.policy["profile"] not in {"v1", "two_stage"}:
            raise ValueError("Unknown scoring profile")
        self.two_stage = self.policy["profile"] == "two_stage"
        if self.two_stage:
            d, angle = self.policy["position_mm"], self.policy["rotation_deg"]
            if not np.isfinite(d) or d <= 0 or not 0 < angle <= 180:
                raise ValueError("Expected positive distance and rotation thresholds up to 180 degrees")
        elif self.policy.get("containers"):
            raise ValueError("Container rules require two-stage scoring")
        self.containers = {}
        for slot, spec in self.policy.get("containers", {}).items():
            rule = ContainerRule(**spec)
            j, c = self.slots.index(slot), self.slots.index(rule.container)
            if j == c or keys.count(keys[c]) != 1:
                raise ValueError("Expected a distinct, unambiguous container")
            candidates = np.flatnonzero(np.array(keys) == keys[j])
            self.containers[j] = (rule, c, candidates)
        self.goal_inv = Rotation.from_matrix(self.goal[:, :3, :3]).inv()
        self.stable_inv = Rotation.from_matrix(self.stable).inv()

    @classmethod
    def from_task(cls, directory, *, symmetries=SYMMETRIES, yaw_periods=None, **kwargs):
        items = json.loads((directory / "tidy.json").read_text())["items"]
        assets = assets_for(directory, items, symmetries=symmetries, yaw_periods=yaw_periods)
        kwargs.setdefault("policy", scoring_policy(directory.name))
        return cls(items, assets, **kwargs)

    def _errors(self, poses):
        if poses.keys() != set(self.slots):
            raise ValueError("Physics slots disagree with the target")
        data = np.array([poses[s] for s in self.slots], dtype=float)
        if data.shape != (len(self.slots), 7) or not np.isfinite(data).all():
            raise ValueError("Invalid physics pose")
        measured = Rotation.from_quat(data[:, [4, 5, 6, 3]])
        actual = measured.as_matrix() @ self.stable.transpose(0, 2, 1)
        # Rows are actual slots, columns are candidate target slots.
        delta = data[:, None, :3] - self.goal[:, :3, 3]
        xy = np.linalg.norm(delta[:, :, :2], axis=-1)
        z = np.abs(delta[:, :, 2])
        rel = self.goal[:, :3, :3].transpose(0, 2, 1) @ actual[:, None]
        tilt, yaw, angle = _angles(rel)
        raw_tilt, raw_yaw = tilt.copy(), yaw.copy()
        yaw[:, self.half_turn] = np.minimum(yaw[:, self.half_turn], 180 - yaw[:, self.half_turn])
        # Original yaw-only quaternion formula, evaluated on every same-asset pair.
        i, j = self.pairs
        relative = self.goal_inv[j] * measured[i] * self.stable_inv[i]
        zq, wq = np.abs(relative.as_quat()[:, 2:]).T
        closest = np.where(self.half_turn[j], np.maximum(zq, wq), wq)
        closest = np.where(self.sensitive[j], closest, np.hypot(zq, wq))
        adjusted = np.zeros_like(angle)
        adjusted[i, j] = np.degrees(2 * np.arccos(closest.clip(0, 1)))
        for ids, symmetry in self.symmetries:
            block = np.ix_(ids, ids)
            tilt[block], yaw[block], adjusted[block] = _angles(symmetry.residual(rel[block]))
        relations = {}
        for j, (rule, c, candidates) in self.containers.items():
            local = actual[c].T
            upright = local[2, 2] >= np.cos(np.radians(CONFIG["object"]["upright_tol_deg"]))
            for i in candidates:
                inside = rule.contains(local @ (data[i, :3] - data[c, :3]), local @ actual[i])
                relations[i, j] = dict(rule="container", container=rule.container,
                                       inside=inside, container_upright=bool(upright))
        return xy, z, adjusted, tilt, yaw, angle, raw_tilt, raw_yaw, relations

    def _two_stage_match(self, xy, z, rotation, relations, position_only=False):
        # Suppress floating-point roundoff at the strict gate (e.g. acos at 20°).
        d = np.round(1000 * np.hypot(xy, z) / self.policy["position_mm"], 10)
        a = 0 if position_only else np.round(rotation / self.policy["rotation_deg"], 10)
        quality = np.maximum(0, 1 - d**2) * np.maximum(0, 1 - a**2)
        for pair, rel in relations.items():
            quality[pair] = rel["inside"] and rel["container_upright"]
        targets = np.arange(len(self.slots))
        for ids in self.groups:
            if len(ids) > 1:
                # Match the most correct objects first, then maximize their precision.
                block = quality[np.ix_(ids, ids)]
                priority = (block > 0) * (len(ids) + 1) + block
                _, cols = linear_sum_assignment(priority, maximize=True)
                targets[ids] = ids[cols]
        return targets, quality[np.arange(len(targets)), targets]

    def layout_quality(self, poses):
        """Mean over all objects, including those receiving zero credit."""
        xy, z, rotation, *_, relations = self._errors(poses)
        if self.two_stage:
            _, scores = self._two_stage_match(xy, z, rotation, relations)
            return float(scores.mean())
        quality = (.5 + .5 / (1 + (rotation / 40)**2)) / (1 + (xy / .06)**2 + (z / .04)**2)
        total = 0.
        for ids in self.groups:
            block = quality[np.ix_(ids, ids)]
            total += block[linear_sum_assignment(block, maximize=True)].sum()
        return float(total / len(self.slots))

    def _v1_placement(self, xy, z, tilt, yaw, position_only):
        cfg = CONFIG["object"]
        errors = np.stack([xy / cfg["pos_tol_m"], z / cfg["z_tol_m"],
                           tilt / cfg["upright_tol_deg"], yaw * self.sensitive / cfg["yaw_tol_deg"]])
        if position_only:
            errors = errors[:2]
        placed = (errors <= 1).all(axis=0)
        targets = np.arange(len(self.slots))
        for ids in self.groups:
            if len(ids) > 1:
                # Each mismatch costs more than all tie-break distances combined.
                cost = (~placed) * (len(ids) + 1) + np.tanh(errors.mean(axis=0))
                _, cols = linear_sum_assignment(cost[np.ix_(ids, ids)])
                targets[ids] = ids[cols]
        return targets, placed[np.arange(len(targets)), targets]

    def compare(self, poses, *, position_only=False):
        xy, z, rotation, tilt, yaw, angle, raw_tilt, raw_yaw, relations = self._errors(poses)
        if self.two_stage:
            targets, scores = self._two_stage_match(xy, z, rotation, relations, position_only)
            placed = scores > 0
        else:
            targets, placed = self._v1_placement(xy, z, tilt, yaw, position_only)
        result = {self.slots[i]: dict(target=self.slots[j], placed=bool(placed[i]),
                                    position_error_mm=1000 * hypot(xy[i, j], z[i, j]),
                                    rotation_error_deg=float(rotation[i, j]),
                                    xy_m=float(xy[i, j]), z_m=float(z[i, j]),
                                    tilt_deg=float(tilt[i, j]), yaw_deg=float(yaw[i, j]),
                                    angle_deg=float(angle[i, j]), check_yaw=bool(self.sensitive[i]))
                for i, j in enumerate(targets)}
        if self.two_stage:
            for i, j in enumerate(targets):
                obj = result[self.slots[i]]
                if not position_only:
                    obj.update(score=float(100 * scores[i]), rule="pose")
                if (i, j) in relations:
                    obj.update(relations[i, j], check_yaw=False)
        for i in np.flatnonzero(self.half_turn):
            result[self.slots[i]]["raw_yaw_deg"] = float(raw_yaw[i, targets[i]])
        for ids, _ in self.symmetries:
            for i in ids:
                j = targets[i]
                result[self.slots[i]].update(raw_yaw_deg=float(raw_yaw[i, j]),
                                             raw_tilt_deg=float(raw_tilt[i, j]))
        return result

    def update(self, poses, sample, seconds):
        objects = self.compare(poses)
        n = sum(obj["placed"] for obj in objects.values())
        state = sample["state"]
        free = (state["width"] >= self.open_width and not state["left_contact"]
                and not state["right_contact"] and not sample["moving"])
        if n != len(objects) or not free:
            self.since = None
        elif self.since is None:
            self.since = seconds
        success = self.since is not None and self.since + self.settle <= min(seconds, self.limit)
        metrics = dict(mean_position_error_mm=mean(o["position_error_mm"] for o in objects.values()),
                       mean_rotation_error_deg=mean(o["rotation_error_deg"] for o in objects.values()),
                       placed=n, total=len(objects), object_acc=round(n/len(objects), 6))
        # Stability describes the current frame. The deadline is independent of it.
        return Report(success, seconds >= self.limit, metrics, objects)
