import argparse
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


def main():
    parser = argparse.ArgumentParser(description="Draw with the SCARA in MuJoCo.")
    parser.add_argument("--trajectory", choices=(*TRAJECTORY_NAMES, "outline-inset"),
                        default="primitives")
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
    data = mujoco.MjData(model)
    playback = Playback(model, data, args.trajectory)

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
                    playback.step()
                    ink.record(data, viewer.user_scn)
            viewer.sync()
            remaining = steps_per_frame * model.opt.timestep - (time.monotonic() - frame_start)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
