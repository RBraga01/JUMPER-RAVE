"""Replay the final jump with a free base, bounded motors and ground contact."""
import argparse
import copy
import hashlib
import json
import xml.etree.ElementTree as ET
from importlib.resources import files
from pathlib import Path

import mujoco
import numpy as np

DATA = files("jumper_rave").joinpath("data")


def load_stage(model_path, take, joints):
    xml = model_path.read_bytes().replace(b"\r\n", b"\n")
    if hashlib.sha256(xml).hexdigest() != take["model_xml_sha256"]:
        raise ValueError(f"Expected jumper.xml from upstream commit {take['model_commit']}")
    root = ET.fromstring(xml)
    root.find("compiler").set("meshdir", str(model_path.resolve().parent))
    stage = ET.fromstring(DATA.joinpath("stage.xml").read_bytes())
    root.find("asset").append(stage.find("mesh"))
    shell = root.find(".//body[@name='upper_shell_link']")
    shell.remove(shell.find("geom[@name='upper_shell_link_meshcol']"))
    shell.extend([stage.find("geom"), stage.find("body")])
    root.find("worldbody").extend(stage.find("terrain"))
    # Two fixed lights make the space between the feet and the deck readable.
    world = root.find("worldbody")
    ET.SubElement(world, "light", type="directional", pos="2 -1.5 3",
                  dir="-.6 .4 -1", diffuse=".9 .86 .78")
    ET.SubElement(world, "light", type="directional", pos="0 2 2",
                  dir=".4 -.9 -1", diffuse=".48 .65 .85", castshadow="false")
    actuators = ET.SubElement(root, "actuator")
    for joint in joints:
        ET.SubElement(actuators, "motor", name=f"{joint}_motor", joint=joint)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def motor_step(target, position, speed, heat, kp, kd, dt, *, availability=1.0):
    rate = np.abs(speed)
    limit = np.minimum(np.where(heat >= 1, 1.2, 1.7464),
                       1.7464 * np.exp(-np.maximum(rate - 30.7352, 0) / 25.1851))
    limit[rate >= 63.9838] = 0
    limit *= availability
    torque = np.clip(kp * (target - position) - kd * speed, -limit, limit)
    thermal_time = .3 / -np.log(1 - (1.2 / 1.7464) ** 2)
    heat += dt / thermal_time * ((torque / 1.2) ** 2 - heat)
    return torque


def render_apex(model, data, path):
    from PIL import Image

    camera = mujoco.MjvCamera()
    camera.lookat[:] = [1.18, 0, .235]
    camera.distance, camera.elevation, camera.azimuth = .89, -19, 150
    options = mujoco.MjvOption()
    options.geomgroup[1] = 0
    options.sitegroup[:] = 0
    with mujoco.Renderer(model, height=480, width=800) as renderer:
        renderer.update_scene(data, camera=camera, scene_option=options)
        Image.fromarray(renderer.render()).save(path)


def replay(model_path, image_path=None):
    take = json.loads(DATA.joinpath("take.json").read_text(encoding="utf-8"))
    with DATA.joinpath("jump.csv").open("r", encoding="ascii") as stream:
        joints = stream.readline().strip().split(",")
        targets = np.loadtxt(stream, delimiter=",", ndmin=2)
    model = load_stage(model_path, take, joints)
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, np.array(take["integration_state"]),
                       mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(model, data)
    heat = np.array(take["heat"])
    joint_ids = model.actuator_trnid[:, 0]
    qa, va = model.jnt_qposadr[joint_ids], model.jnt_dofadr[joint_ids]
    low, high = model.jnt_range[joint_ids].T
    dt = model.opt.timestep
    floors = {model.geom(n).id for n in ("ground", "ramp", "deck", "top")}
    top = model.geom("top").id
    limbs = {"LF", "RF", "LM", "RM", "LR", "RR"}
    base = model.body("base_link").id
    start = data.time
    airborne, heights = [], []
    max_height = -np.inf
    apex_state = None
    wrench = np.zeros(6)
    for target in np.clip(targets, low, high):
        mujoco.mj_kinematics(model, data)
        for _ in range(take["steps_per_command"]):
            data.ctrl[:] = motor_step(target, data.qpos[qa], data.qvel[va], heat,
                                      take["kp"], take["kd"], dt)
            mujoco.mj_step(model, data)
            load = 0.
            supported = set()
            for i, contact in enumerate(data.contact):
                a, b = map(int, contact.geom)
                if b in floors:
                    a, b = b, a
                if a not in floors or contact.efc_address < 0:
                    continue
                mujoco.mj_contactForce(model, data, i, wrench)
                load += max(wrench[0], 0.)
                limb = model.geom(b).name[:2]
                if a == top and limb in limbs and wrench[0] > .1:
                    supported.add(limb)
            airborne.append(load < .025)
            h = data.subtree_com[base, 2]
            heights.append(h)
            if airborne[-1] and h > max_height:
                max_height = h
                if image_path is not None:
                    apex_state = copy.copy(data)
    edges = np.flatnonzero(np.diff(np.r_[False, airborne, False])).reshape(-1, 2)
    if not len(edges):
        raise RuntimeError("Replay produced no flight")
    first, last = max(edges, key=lambda pair: pair[1] - pair[0])
    if image_path is not None:
        render_apex(model, apex_state, image_path)
    return dict(duration_s=round(data.time-start, 6), flight_s=round((last-first)*dt, 6),
                com_rise_m=round(float(max(heights[first:last])-heights[first]), 6),
                landing_supports=len(supported), warnings=sum(int(w.number) for w in data.warning))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--model", required=True, type=Path, help="Pinned upstream jumper.xml")
    cli.add_argument("--image", type=Path, help="Save a native MuJoCo view at the jump apex")
    args = cli.parse_args()
    try:
        result = replay(args.model, args.image)
    except (OSError, ValueError) as error:
        cli.exit(1, f"{error}\n")
    print(json.dumps(result))


if __name__ == "__main__":
    main()
