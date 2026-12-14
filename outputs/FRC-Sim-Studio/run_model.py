"""Run the configured motor in an interactive physics viewer."""
import math
from pathlib import Path
import sys
import threading
import time

import mujoco
from mujoco import viewer

scene = Path(sys.argv[1])
voltage = float(sys.argv[2])
drive = sys.argv[3]
model = mujoco.MjModel.from_xml_path(str(scene))
data = mujoco.MjData(model)
drive_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, drive) if drive else -1
reset = threading.Event()


def command_start():
    if drive_id >= 0:
        data.ctrl[drive_id] = voltage


def key_callback(key):
    if key in (ord("R"), ord("r")):
        reset.set()


command_start()
with viewer.launch_passive(model, data, key_callback=key_callback) as handle:
    deadline = time.perf_counter()
    while handle.is_running():
        now = time.perf_counter()
        deadline = max(deadline, now - .03)
        with handle.lock():
            if reset.is_set():
                mujoco.mj_resetData(model, data)
                command_start()
                reset.clear()
            while deadline <= now:
                mujoco.mj_step(model, data)
                deadline += model.opt.timestep
        handle.sync()
        time.sleep(.008)
