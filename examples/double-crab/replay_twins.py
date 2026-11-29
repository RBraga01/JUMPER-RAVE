"""Reproduce the approved Double Crab take from joint targets on a free base."""
import argparse
import copy
import gzip
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from jumper_rave.replay import motor_step

HERE = Path(__file__).resolve().parent


def assemble(model_path, take):
    source = model_path.read_bytes().replace(b"\r\n", b"\n")
    if hashlib.sha256(source).hexdigest() != take["model_xml_sha256"]:
        raise ValueError(f"Expected jumper.xml from upstream commit {take['model_commit']}")
    root = ET.fromstring(source)
    root.find("compiler").set("meshdir", str(model_path.resolve().parent))
    root.find("option").set("timestep", ".001")
    root.remove(root.find("sensor"))
    fixture = ET.parse(HERE / "fixture.xml").getroot()
    root.find("asset").extend(fixture.find("asset"))
    world = root.find("worldbody")
    first = world.find("body")
    world.remove(first)
    world.extend(fixture.find("floor_and_lights"))
    second = copy.deepcopy(first)
    second.remove(second.find("joint[@type='free']"))
    second.set("quat", "0 0 1 0")
    second.set("pos", take["docking_position"])

    for prefix, body, paint in (("A_", first, ".03 .55 .62 1"), ("B_", second, ".97 .28 .14 1")):
        for node in body.iter():
            name = node.get("name")
            if name is None:
                continue
            node.set("name", prefix + name)
            if node.tag == "geom" and node.get("class") == "visual":
                red, green, *_ = map(float, node.get("rgba", "1 1 1 1").split())
                if "shell" in name or (red > .6 and green < .3):
                    node.set("rgba", paint)
                elif "hip_" in name or "shoulder" in name:
                    node.set("rgba", ".8 .58 .31 1")

    world.append(first)
    first.append(second)
    first.find("body[@name='A_upper_shell_link']").append(fixture.find("body[@name='collar']"))
    actuators = ET.SubElement(root, "actuator")
    for name in take["joint_order"]:
        ET.SubElement(actuators, "motor", joint=name, name=f"{name}_motor")
    collar = gzip.decompress((HERE / "collar.stl.gz").read_bytes())
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"),
                                           assets={"collar.stl": collar})
    model.geom_friction[model.geom("floor").id, 0] = take["floor_friction"]
    return model


def replay(model_path):
    take = json.loads((HERE / "take.json").read_text(encoding="utf-8"))
    model = assemble(model_path, take)
    data = mujoco.MjData(model)
    with np.load(HERE / "commands.npz", allow_pickle=False) as inputs:
        targets = inputs["targets"]
        heat = inputs["heat"]
        data.qpos[:] = inputs["qpos"]
    mujoco.mj_forward(model, data)
    joint_ids = model.actuator_trnid[:, 0]
    qa, va = model.jnt_qposadr[joint_ids], model.jnt_dofadr[joint_ids]
    low, high = model.jnt_range[joint_ids].T
    if targets.shape[1] != model.nu or not np.all((targets >= low) & (targets <= high)):
        raise ValueError("Recorded targets do not match the joint limits")
    # Read body frames at each physics step. Only joint motors drive the rollout.
    bodies = {unit: model.body(unit + "_base_link").id for unit in ("A", "B")}
    steps = len(targets) * take["steps_per_target"]
    poses = {unit: np.empty((steps, 5)) for unit in bodies}
    for step in range(steps):
        target = targets[step // take["steps_per_target"]]
        data.ctrl[:] = motor_step(target, data.qpos[qa], data.qvel[va], heat, 10., .5,
                                  model.opt.timestep, availability=take["torque_availability"])
        mujoco.mj_step(model, data)
        for unit, body in bodies.items():
            rot = data.xmat[body].reshape(3, 3)
            poses[unit][step, :2] = data.xpos[body, :2]
            poses[unit][step, 2:4] = rot[:2, 0]
            poses[unit][step, 4] = np.arctan2(-rot[2, 0], rot[2, 2])
    results = []
    for stage in take["stages"]:
        section = poses[stage["unit"]][stage["start"]:stage["stop"]]
        if stage["measure"] == "progress_m":
            heading = section[0, 2:4]
            value = (section[-1, :2] - section[0, :2]) @ heading / np.linalg.norm(heading)
        else:
            # The roll command follows a 500 ms stance at the start of each transfer.
            pitch = np.unwrap(section[:, 4])
            value = np.rad2deg(pitch[-1] - pitch[499])
        results.append({"name": stage["name"], stage["measure"]: round(float(value), 5)})
    return {"duration_s": round(data.time, 3), "stages": results,
            "warnings": sum(int(w.number) for w in data.warning)}


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--model", required=True, type=Path, help="Path to the pinned upstream jumper.xml")
    print(json.dumps(replay(cli.parse_args().model), indent=2))
