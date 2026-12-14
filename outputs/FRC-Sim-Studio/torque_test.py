"""Torque-cap tests for the local MuJoCo workbench."""
from pathlib import Path
import math

import mujoco
import numpy as np


def torque_test(scene: Path, mode: str, voltage: float, target: float, duration: float, motor_id: int | None = None):
    """Find the lowest tested per-motor torque cap that meets a motion target."""
    if not all(math.isfinite(value) for value in (voltage, target, duration)):
        raise ValueError("Use finite test settings.")
    if not 0 < abs(voltage) <= 60 or target <= 0 or not .1 <= duration <= 10:
        raise ValueError("Enter nonzero voltage, a positive target, and a duration from 0.1 to 10 seconds.")
    model = mujoco.MjModel.from_xml_path(str(scene))
    steps = math.ceil(duration / model.opt.timestep)
    if steps > 30_000:
        raise ValueError("Use a shorter test for this model's timestep.")
    foam_body = None
    joint_id = None
    if mode == "pickup":
        names = ["Rollers_Kraken_3_V"]
        foam_body = model.body("foam_piece").id
        motors = [model.actuator(name).id for name in names]
        progress_limit = target / 1000
    elif mode == "pivot":
        names = ["Pivot_Kraken_1_V", "Pivot_Kraken_4_V"]
        motors = [model.actuator(name).id for name in names]
        joint_id = model.joint("CAD_deployment_pivot").id
        progress_limit = math.radians(target)
    elif mode == "shaft":
        if motor_id is None or not 0 <= motor_id < model.nu:
            raise ValueError("Choose a shaft motor.")
        motors = [motor_id]
        names = [model.actuator(motor_id).name]
        joint_id = int(model.actuator_trnid[motor_id, 0])
        progress_limit = math.radians(target)
    else:
        raise ValueError("Choose a torque test.")

    if joint_id is not None and model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_HINGE:
        raise ValueError("The shaft torque test requires a hinge joint.")
    for index in motors:
        if model.actuator_trntype[index] != mujoco.mjtTrn.mjTRN_JOINT:
            raise ValueError("This test needs a rotational actuator attached to a joint.")
        if model.actuator_dyntype[index] != mujoco.mjtDyn.mjDYN_NONE or model.actuator_biastype[index] != mujoco.mjtBias.mjBIAS_AFFINE:
            raise ValueError("Select a voltage-driven motor with a torque-speed model.")
        if model.actuator_ctrllimited[index] and not model.actuator_ctrlrange[index, 0] <= voltage <= model.actuator_ctrlrange[index, 1]:
            raise ValueError(f"The voltage is outside the range of {model.actuator(index).name}.")
        if not model.actuator_forcelimited[index]:
            raise ValueError(f"Set a torque or current limit for {model.actuator(index).name} first.")
    caps = np.minimum(model.actuator_forcerange[motors, 1], -model.actuator_forcerange[motors, 0])
    if min(caps) <= 0:
        raise ValueError("The selected motor needs a bidirectional torque limit.")
    directions = 1 if mode == "pickup" else math.copysign(1., voltage * model.actuator_gear[motors[0], 0])

    def trial(fraction):
        model.actuator_forcerange[motors, 0] = -caps * fraction
        model.actuator_forcerange[motors, 1] = caps * fraction
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        qpos = int(model.jnt_qposadr[joint_id]) if joint_id is not None else None

        def measure():
            return float(data.xpos[foam_body, 1]) if foam_body is not None else float(data.qpos[qpos])

        start = measure()
        data.ctrl[motors] = voltage
        peak = np.zeros(len(motors))
        max_progress = 0.
        for _ in range(steps):
            mujoco.mj_step(model, data)
            peak = np.maximum(peak, np.abs(data.actuator_force[motors]))
            max_progress = max(max_progress, directions * (measure() - start))
            if any(w.number for w in data.warning):
                raise ValueError("MuJoCo reported instability during the torque test.")
            if max_progress >= progress_limit:
                return {"passed": True, "time": float(data.time), "peak": peak, "progress": max_progress}
        return {"passed": False, "time": float(data.time), "peak": peak, "progress": max_progress}

    baseline = trial(1.)
    lowest = None
    below = None
    if baseline["passed"]:
        if trial(0.)["passed"]:
            lowest = 0.
        else:
            # This is a tested bracket, not a claim that contact outcomes are monotonic.
            above = 1.
            below = 0.
            for sample in (.125, .25, .375, .5, .625, .75, .875):
                if trial(sample)["passed"]:
                    above = sample
                    break
                below = sample
            for _ in range(6):
                mid = (above + below) / 2
                if trial(mid)["passed"]:
                    above = mid
                else:
                    below = mid
            lowest = above

    factor = 1000 if mode == "pickup" else 180 / math.pi
    return {"passed": baseline["passed"], "time": baseline["time"], "target": target,
            "voltage": voltage, "progress": baseline["progress"] * factor,
            "units": "mm" if mode == "pickup" else "deg", "duration": duration,
            "motors": [{"name": name, "max": float(caps[i]), "peak": float(baseline["peak"][i]),
                        "lowest": None if lowest is None else float(caps[i] * lowest),
                        "below": None if below is None else float(caps[i] * below),
                        "gear": abs(float(model.actuator_gear[motors[i], 0]))}
                       for i, name in enumerate(names)],
            "joint_torque_peak_bound": float(np.dot(baseline["peak"], np.abs(model.actuator_gear[motors, 0])))}
