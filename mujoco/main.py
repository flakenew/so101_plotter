import mujoco
import mujoco.viewer
import time

model = mujoco.MjModel.from_xml_path("scene.xml")
data = mujoco.MjData(model)

data.ctrl[0] = 0.5
data.ctrl[1] = -0.5
data.ctrl[2] = 0.2


with mujoco.viewer.launch_passive(model, data) as viewer:
	while viewer.is_running():
		mujoco.mj_step(model, data)
		viewer.sync()
		time.sleep(model.opt.timestep)
