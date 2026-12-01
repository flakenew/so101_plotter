import argparse
from itertools import repeat
import math
from pathlib import Path
import time

import mujoco
import mujoco.viewer
import numpy as np

from trajectory import Playback, TRAJECTORY_NAMES


class InkTrail:
    def __init__(self, model):
        self.contact_pair = {model.geom("table").id, model.geom("marker_contact").id}
        paper = model.geom("paper")
        self.lower = paper.pos[:2] - paper.size[:2]
        self.upper = paper.pos[:2] + paper.size[:2]
        self.height = paper.pos[2] + paper.size[2] + 0.0001
        self.previous = None
        self.color = np.array([0.08, 0.18, 0.68, 1.0], dtype=np.float32)

    def record(self, data, scene):
        xy = data.site("pen_tcp").xpos[:2]
        on_paper = np.all((self.lower <= xy) & (xy <= self.upper))
        touching = any(
            contact.efc_address >= 0 and {contact.geom1, contact.geom2} == self.contact_pair
            for contact in data.contact
        )
        if not on_paper or not touching:
            self.previous = None
            return

        point = np.array([*xy, self.height])
        if self.previous is not None and np.linalg.norm(point - self.previous) < 0.0005:
            return
        if scene.ngeom >= scene.maxgeom:
            return

        geom = scene.geoms[scene.ngeom]
        radius = 0.00055
        mujoco.mjv_initGeom(
            geom, mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, radius), point,
            np.eye(3).ravel(), self.color,
        )
        if self.previous is not None:
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, radius, self.previous, point)
        scene.ngeom += 1
        self.previous = point


def drawing_commands(model, data):
    """Convert two drawing paths to actuator targets using the loaded model's rest pose."""
    mujoco.mj_forward(model, data)
    shoulder = data.body("shoulder_link").xpos[:2].copy()
    elbow = data.body("forearm_link").xpos[:2].copy()
    home = data.site("pen_tcp").xpos[:2].copy()
    upper_arm, forearm = elbow - shoulder, home - elbow
    l1, l2 = np.linalg.norm(upper_arm), np.linalg.norm(forearm)
    shoulder_zero = math.atan2(upper_arm[1], upper_arm[0])
    elbow_zero = math.atan2(forearm[1], forearm[0]) - shoulder_zero
    dt = model.opt.timestep
    up = float(model.actuator("pen_motor").ctrlrange[1])
    lower, upper = model.actuator_ctrlrange.T

    def target(point, lift):
        x, y = point - shoulder
        bend = math.acos((x*x + y*y - l1*l1 - l2*l2) / (2*l1*l2))
        turn = math.atan2(y, x) - math.atan2(l2 * math.sin(bend), l1 + l2 * math.cos(bend))
        control = np.array([turn - shoulder_zero, bend - elbow_zero, lift])
        if np.any((control < lower) | (control > upper)):
            raise ValueError(f"Drawing target {point} exceeds actuator limits")
        return control

    def movement(start, end, lift):
        steps = max(1, math.ceil(np.linalg.norm(end - start) / (0.05 * dt)))
        for point in np.linspace(start, end, steps + 1)[1:]:
            yield target(point, lift)

    center = model.geom("paper").pos[:2]
    line = center + np.array([[-0.07, -0.06], [0.07, -0.06]])
    angle = np.linspace(0, 2 * math.pi, 101)
    circle = center + [0.0, 0.035] + 0.04 * np.column_stack((np.cos(angle), np.sin(angle)))

    position = home
    settle_steps = math.ceil(0.65 / dt)
    yield target(home, up)
    for stroke in (line, circle):
        yield from movement(position, stroke[0], up)
        yield from repeat(target(stroke[0], up), settle_steps)
        yield from repeat(target(stroke[0], 0.0), settle_steps)
        for start, end in zip(stroke, stroke[1:]):
            yield from movement(start, end, 0.0)
        position = stroke[-1]
        yield from repeat(target(position, 0.0), settle_steps)
        yield from repeat(target(position, up), settle_steps)


def main():
    parser = argparse.ArgumentParser(description="Draw with the SCARA in MuJoCo.")
    parser.add_argument("--trajectory", choices=(*TRAJECTORY_NAMES, "outline-inset", "primitives"),
                        default="primitives")
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
    data = mujoco.MjData(model)
    if args.trajectory == "primitives":
        commands = drawing_commands(model, data)
        data.ctrl[:] = next(commands)
        data.joint("pen_lift").qpos[0] = data.ctrl[model.actuator("pen_motor").id]
        mujoco.mj_forward(model, data)

        def step():
            command = next(commands, None)
            if command is not None:
                data.ctrl[:] = command
            mujoco.mj_step(model, data)
    else:
        step = Playback(model, data, args.trajectory).step

    ink = InkTrail(model)
    steps_per_frame = max(1, round(1 / (60 * model.opt.timestep)))

    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            viewer.cam.fixedcamid = model.camera("top_view").id

        while viewer.is_running():
            frame_start = time.monotonic()
            with viewer.lock():
                for _ in range(steps_per_frame):
                    step()
                    ink.record(data, viewer.user_scn)
            viewer.sync()
            remaining = steps_per_frame * model.opt.timestep - (time.monotonic() - frame_start)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
