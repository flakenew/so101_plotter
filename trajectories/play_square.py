import csv
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer

scene, trajectory = map(Path, sys.argv[1:])
model = mujoco.MjModel.from_xml_path(str(scene.resolve()))
data = mujoco.MjData(model)
with trajectory.open() as stream:
    rows = list(csv.DictReader(stream))
names = ("shoulder_pan", "elbow_pan", "pen_lift")
motors = ("shoulder_motor", "elbow_motor", "pen_motor")
ids = [model.actuator(name).id for name in motors]
def target(row):
    return [float(row[name + "_rad"]) for name in names]

for name, angle in zip(names, target(rows[0])):
    data.joint(name).qpos[0] = angle
mujoco.mj_forward(model, data)
with mujoco.viewer.launch_passive(model, data) as viewer:
    viewer.cam.lookat[:] = [.24, 0, .04]
    viewer.cam.distance = .65
    viewer.cam.elevation = -65
    input("Press Enter in this terminal to start: ")
    start = time.perf_counter()
    for row in rows:
        if not viewer.is_running():
            break
        while data.time + model.opt.timestep / 2 < float(row["time_s"]):
            mujoco.mj_step(model, data)
        data.ctrl[ids] = target(row)
        viewer.sync()
        time.sleep(max(0, start + data.time - time.perf_counter()))
    if viewer.is_running():
        input("Finished. Press Enter to close: ")
