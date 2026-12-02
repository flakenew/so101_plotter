import csv
from pathlib import Path
import sys

import mujoco
import numpy as np


TRAJECTORIES = Path(__file__).resolve().parents[1] / "trajectories"
TRAJECTORY_NAMES = ("outline", "grid", "square", "triangle", "primitives")
JOINTS = ("shoulder_pan", "elbow_pan", "pen_lift")
MOTORS = ("shoulder_motor", "elbow_motor", "pen_motor")


class Playback:
    def __init__(self, model, data, name):
        source = "outline" if name == "outline-inset" else name
        columns = ("time_s", "x_m", "y_m", "z_m", *(joint + "_rad" for joint in JOINTS))
        with (TRAJECTORIES / f"{source}.csv").open(newline="") as stream:
            rows = np.array([
                [float(row[column]) for column in columns]
                for row in csv.DictReader(stream)
            ])
        self.times = rows[:, 0]
        self.points = rows[:, 1:4].copy()
        self.targets = rows[:, 4:].copy()
        if name == "outline-inset":
            # Reuse the team's IK without regenerating or modifying any CSVs.
            sys.path.insert(0, str(TRAJECTORIES))
            try:
                from trajectories import joints
            finally:
                sys.path.pop(0)
            paper = model.geom("paper")
            half_size = paper.size[:2]
            self.points[:, :2] = paper.pos[:2] + (
                self.points[:, :2] - paper.pos[:2]
            ) * ((half_size - 0.001) / half_size)
            self.targets = np.array([joints(*point) for point in self.points])

        self.joint_ids = [model.joint(name).id for name in JOINTS]
        self.motor_ids = [model.actuator(name).id for name in MOTORS]
        self.qpos_ids = model.jnt_qposadr[self.joint_ids]
        self.dof_ids = model.jnt_dofadr[self.joint_ids]
        self.model = model
        self.data = data
        self.index = 0
        data.qpos[self.qpos_ids] = self.targets[0]
        data.ctrl[self.motor_ids] = self.targets[0]
        mujoco.mj_forward(model, data)

    def step(self):
        """Advance one physics step and return the CSV index when its time arrives."""
        mujoco.mj_step(self.model, self.data)
        next_index = self.index + 1
        if next_index < len(self.times) and (
            self.data.time + self.model.opt.timestep / 2 >= self.times[next_index]
        ):
            self.index = next_index
            self.data.ctrl[self.motor_ids] = self.targets[next_index]
            return next_index
        return None
