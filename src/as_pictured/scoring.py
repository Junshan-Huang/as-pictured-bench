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
from .sources.organizeit import YAW_PERIODS, assets_for

CONFIG = tomllib.loads((ROOT / "configs/benchmark.toml").read_text())


@dataclass
class Report:
    success: bool
    timed_out: bool
    metrics: dict
    objects: dict


class Scorer:
    def __init__(self, items, assets, *, time_limit_s=None, max_width=0.14):
        episode = CONFIG["episode"]
        self.limit = episode["time_limit_s"] if time_limit_s is None else time_limit_s
        self.open_width = max_width * episode["open_fraction"]
        self.settle = episode["settle_s"]
        self.since = None
        self.slots = [i["slot"] for i in items]
        keys = [i["asset_id"] for i in items]
        self.groups = [np.flatnonzero(np.array(keys) == key) for key in dict.fromkeys(keys)]
        self.sensitive = np.array([assets[k]["yaw_sensitive"] for k in keys], dtype=bool)
        periods = [assets[k].get("yaw_period_deg", 360) for k in keys]
        if not set(periods) <= {180, 360}:
            raise ValueError("Expected an asset yaw period of 180 or 360 degrees")
        self.half_turn = np.array(periods) == 180
        self.stable = np.array([assets[k]["stable_rotation"] for k in keys])
        self.goal = np.array([i["transform"] for i in items], dtype=float)
        if not self.slots or len(set(self.slots)) != len(items) or self.limit <= 0:
            raise ValueError("Expected unique object slots and positive duration")
        self.goal_inv = Rotation.from_matrix(self.goal[:, :3, :3]).inv()
        self.stable_inv = Rotation.from_matrix(self.stable).inv()

    @classmethod
    def from_task(cls, directory, *, yaw_periods=YAW_PERIODS, **kwargs):
        items = json.loads((directory / "tidy.json").read_text())["items"]
        return cls(items, assets_for(directory, items, yaw_periods=yaw_periods), **kwargs)

    def compare(self, poses, *, position_only=False):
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
        tilt = np.degrees(np.arccos(rel[:, :, 2, 2].clip(-1, 1)))
        yaw = np.abs(np.degrees(np.arctan2(rel[:, :, 1, 0] - rel[:, :, 0, 1],
                                          rel[:, :, 0, 0] + rel[:, :, 1, 1])))
        raw_yaw = yaw.copy()
        yaw[:, self.half_turn] = np.minimum(yaw[:, self.half_turn], 180 - yaw[:, self.half_turn])
        angle = np.degrees(np.arccos(((np.trace(rel, axis1=2, axis2=3)-1)/2).clip(-1, 1)))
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
        # The scalar component of the relative quaternion is cos(angle / 2).
        # A local half turn exchanges w and z up to sign. Free yaw maximizes
        # this component over all twists about the stable vertical axis.
        relative = self.goal_inv[targets] * measured * self.stable_inv
        zq, wq = np.abs(relative.as_quat()[:, 2:]).T
        closest = np.where(self.half_turn, np.maximum(zq, wq), wq)
        closest = np.where(self.sensitive, closest, np.hypot(zq, wq))
        rotation_error = np.degrees(2 * np.arccos(closest.clip(0, 1)))
        result = {self.slots[i]: dict(target=self.slots[j], placed=bool(placed[i, j]),
                                    position_error_mm=1000 * hypot(xy[i, j], z[i, j]),
                                    rotation_error_deg=float(rotation_error[i]),
                                    xy_m=float(xy[i, j]), z_m=float(z[i, j]),
                                    tilt_deg=float(tilt[i, j]), yaw_deg=float(yaw[i, j]),
                                    angle_deg=float(angle[i, j]), check_yaw=bool(self.sensitive[i]))
                for i, j in enumerate(targets)}
        for i in np.flatnonzero(self.half_turn):
            result[self.slots[i]]["raw_yaw_deg"] = float(raw_yaw[i, targets[i]])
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
        if success:
            metrics["t_stable_success"] = self.since + self.settle
        return Report(success, not success and seconds >= self.limit, metrics, objects)
