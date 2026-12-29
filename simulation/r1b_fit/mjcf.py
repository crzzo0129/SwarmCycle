"""Generate the Ø152 models. Only the topology and naming conventions are shared with Ø175."""
from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from simulation.scripts.compose_mjcf import TOPOLOGIES, U, topology_tree
from .model import (AXES, BODIES, CONFIGS, DEFAULT, HERE, NORMALS, RATIOS, TORQUE_CAP,
                    allowed, read_json, sha256)

# CAD dimensions in the summary are SI. Use explicit inertials. Group 2 is
# visual only; group 3 contacts the ground (bit 1) and other modules in swarms.
COLORS = {
    "frame": "3B6476", "door": "89B5C1", "roof": "ABCBD4", "dock": "386183",
    "wheel_tire_visual": "202830", "wheel_hub": "B1BEC7", "belts": "263642",
    "motors": "314150", "drawer": "778EB2", "electronics": "57949E",
    "battery": "BD5652", "pi": "2B8A68", "odrive": "C97341", "imu": "E79036",
    "mag4_a": "168675", "mag4_b": "168675", "rear_arm": "467798",
    "flywheel_left_disc": "DA9350", "flywheel_right_disc": "DA9350",
}
DAMPING = {"wheel": 0.002, "wheel_motor_rotor": 0.0005, "rear_head": 0.01}
CONTACT = "wheel_tire_collision"


def vec(values):
    return " ".join(f"{float(x):.13g}" for x in values)


def add(parent, tag, **attrib):
    return ET.SubElement(parent, tag, {k.rstrip("_"): str(v) for k, v in attrib.items()})


def robot(summary, config=DEFAULT):
    v = summary["variants"][config]
    geom = summary["geometry"]
    root = ET.Element("mujoco", model=robot_name(config))
    add(root, "compiler", angle="radian", meshdir="meshes", autolimits="true",
        inertiafromgeom="false")
    add(root, "option", timestep="0.001", gravity="0 0 -9.81", integrator="implicitfast",
        cone="elliptic", impratio="10", iterations="80", tolerance="1e-10")
    defaults = add(root, "default")
    add(add(defaults, "default", class_="visual"), "geom", type="mesh", group=2,
        contype=0, conaffinity=0, mass=0)
    for name, bit, friction, dim in [("chassis", 2, "0.6 0.005 0.0001", 3),
                                      ("wheel", 4, "1.0 0.005 0.0005", 4)]:
        if name == "wheel" and "tire_sliding_friction" in v:
            friction = vec([v["tire_sliding_friction"], .005, .0005])
        add(add(defaults, "default", class_="collision_" + name), "geom", group=3,
            contype=bit, conaffinity=1, priority=1, condim=dim, friction=friction,
            rgba="0 0 0 0", solref="0.008 1" if name == "wheel" else "0.004 1",
            solimp="0.95 0.99 0.001")
    asset = add(root, "asset")
    world = add(root, "worldbody")
    bodies = {}
    for name in BODIES:
        r = v["bodies"][name]
        body = add(world if name == "chassis" else bodies["chassis"], "body",
                   name=name, pos=vec(r["origin_m"]))
        bodies[name] = body
        if name == "chassis":
            add(body, "freejoint", name="root")
        else:
            joint = add(body, "joint", name=name.removesuffix("_rotor") + "_joint",
                        type="hinge", axis=vec(np.eye(3)[AXES[name]]), damping=DAMPING.get(name, 0.0002))
            if name == "rear_head":
                joint.attrib.update(limited="true", range=vec(np.radians([-30, 30])),
                                    frictionloss="0.005", solreflimit="0.004 1",
                                    solimplimit="0.95 0.99 0.001")
        inertia = np.asarray(r["I_com"])
        add(body, "inertial", pos=vec(np.subtract(r["com_m"], r["origin_m"])),
            mass=f"{r['mass_kg']:.14g}",
            fullinertia=vec(inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]))

    for mesh, owner in summary["mesh_owners"].items():
        if mesh.startswith("mag4_") and mesh[-1] != v["board"].lower():
            continue
        if mesh.startswith("magnet_") and mesh[7:] not in v["ports"]:
            continue
        color = COLORS.get(mesh, "637382" if mesh.startswith("magnet_") else "A2B2BE")
        rgb = np.array(list(bytes.fromhex(color))) / 255
        add(asset, "mesh", name="m_" + mesh, file=mesh + ".stl", inertia="shell")
        add(bodies[owner], "geom", name="vis_" + mesh, class_="visual",
            mesh="m_" + mesh, rgba=vec([*rgb, 1]))
    add(asset, "mesh", name="m_" + CONTACT, file=CONTACT + ".stl")
    add(bodies["wheel"], "geom", name="col_wheel_tire", class_="collision_wheel",
        type="mesh", mesh="m_" + CONTACT)
    for key, limits in geom["boxes"].items():
        owner = "rear_head" if key == "rear_head" else "chassis"
        lo, hi = np.asarray(limits)
        add(bodies[owner], "geom", name="col_" + key, class_="collision_chassis", type="box",
            pos=vec((lo + hi) / 2 - geom["origins"][owner]), size=vec((hi - lo) / 2))
    for name in ("flywheel_left", "flywheel_right"):
        add(bodies[name], "geom", name="col_" + name, class_="collision_chassis",
            type="cylinder", fromto="0.005 0 0 0.010 0 0", size="0.050")
    for site, pos in geom["sites"].items():
        # Missing magnets are deliberately not weld targets.
        if site.startswith("dock_") and site[5:] not in v["ports"]:
            continue
        owner = "rear_head" if site == "dock_rear" else "chassis"
        add(bodies[owner], "site", name=site, pos=vec(np.subtract(pos, geom["origins"][owner])),
            size="0.004", rgba="0 0 0 0")
    eq = add(root, "equality")
    for follower in ("wheel", "flywheel_left", "flywheel_right"):
        drive = follower.split("_")[0]
        add(eq, "joint", name=follower + "_belt_ratio", joint1=drive + "_motor_joint",
            joint2=follower + "_joint", polycoef=vec([0, RATIOS[drive], 0, 0, 0]),
            solref="0.002 1", solimp="0.99 0.999 0.0001")
    act = add(root, "actuator")
    for drive, cap in TORQUE_CAP.items():
        add(act, "motor", name=drive + "_motor", joint=drive + "_motor_joint",
            gear=1, ctrllimited="true", ctrlrange=vec([-cap, cap]))
    sensors = add(root, "sensor")
    add(sensors, "framequat", name="imu_quat", objtype="site", objname="imu_site")
    add(sensors, "gyro", name="imu_gyro", site="imu_site")
    add(sensors, "accelerometer", name="imu_accel", site="imu_site")
    for name in AXES:
        base = name.removesuffix("_rotor")
        for suffix in ("pos", "vel"):
            add(sensors, "joint" + suffix, name=f"{base}_{suffix}", joint=base + "_joint")
    return root


def scene(config):
    root = ET.Element("mujoco", model=robot_name(config) + "_scene")
    add(root, "include", file=robot_file(config))
    add(root, "statistic", center="0 0 0.192", extent="0.64")
    vis = add(root, "visual")
    add(vis, "headlight", diffuse=".48 .47 .46", ambient=".43 .44 .47", specular=".12 .12 .12")
    add(vis, "global", azimuth=140, elevation=-16, offwidth=1440, offheight=1080)
    add(vis, "quality", shadowsize=3072, offsamples=4)
    add(vis, "map", shadowclip=1, znear=".025")
    asset = add(root, "asset")
    add(asset, "texture", type="skybox", builtin="gradient", rgb1=".67 .75 .82",
        rgb2=".86 .89 .92", width=256, height=1536)
    add(asset, "texture", type="2d", name="grid", builtin="checker", mark="edge",
        rgb1=".78 .81 .84", rgb2=".74 .77 .81", markrgb=".65 .69 .74", width=300, height=300)
    add(asset, "material", name="floor", texture="grid", texuniform="true", texrepeat="5 5")
    world = add(root, "worldbody")
    add(world, "light", pos=".8 -1.1 2", dir="-.40 .35 -1", directional="true",
        diffuse=".5 .48 .45", specular=".17 .17 .17", castshadow="true")
    add(world, "light", pos="-.3 .4 1.5", dir=".3 -.6 -.8", directional="true",
        diffuse=".17 .19 .22", specular=".20 .20 .21", castshadow="false")
    add(world, "geom", name="floor", type="plane", size="0 0 .05", material="floor", contype=1,
        conaffinity=7, condim=4, friction="1.0 0.005 0.0005")
    for name, pos, axes in [("iso_front", ".55 -.51 .40", ".68 .73 0 -.20 .18 .96"),
                             ("side_left", "0 -.72 .202", "1 0 0 0 0 1"),
                             ("iso_rear", "-.53 .51 .42", "-.69 -.72 0 .21 -.21 .95")]:
        add(world, "camera", name=name, pos=pos, xyaxes=axes)
    return root


def robot_name(config):
    return "SwarmCycle" if config == DEFAULT else f"SwarmCycle_{config}"


def robot_file(config):
    return robot_name(config) + ".xml"


def intermodule_contacts(tree):
    """Filter self-collisions but keep physical encounters after disconnects.

    Each module has a bit for the chassis/tires and one for its dock faces.
    Nominal envelopes of complementary male and female docks overlap at
    engagement. Their boxes can hit a neighbor's body but never one another.
    Separate inset disks catch head-on penetration of the opposing faces.
    """
    modules = tree.findall("./worldbody/body")
    n = len(modules)
    if n == 1:
        return
    all_solids = (1 << (1+n)) - 2
    all_faces = all_solids << n
    arm_bit = 1 << (1 + 2*n)
    for i, module in enumerate(modules):
        solid = 2 << i
        face = solid << n
        for geom in module.iter("geom"):
            if not geom.get("class", "").startswith("collision_"):
                continue
            name = geom.get("name").split("_col_")[1]
            arm = name.startswith("dock_") or name in ("rear_fork", "rear_head")
            geom.set("contype", str(arm_bit if arm else solid))
            geom.set("conaffinity", str(1 | (all_solids ^ solid)))
        for body in module.iter("body"):
            for site in body.findall("site"):
                if "_dock_" not in site.get("name"):
                    continue
                port = site.get("name").rsplit("_", 1)[-1]
                axis, sign = NORMALS[port]
                direction = np.eye(3)[axis] * sign
                center = np.fromstring(site.get("pos"), sep=" ")
                # One millimetre per face is a solver allowance, not a
                # measured air gap. A weld still references the exact CAD site.
                ends = np.r_[center - .001*direction, center - .011*direction]
                add(body, "geom", name=f"r{i}_col_face_{port}", class_="collision_chassis",
                    type="cylinder", size=".017", fromto=vec(ends),
                    contype=face, conaffinity=all_faces ^ face)


def swarm_tree(base, config, topology, fast):
    if not allowed(config, topology):
        raise ValueError(f"{config} lacks the magnets for {topology}")
    tree = topology_tree(topology, base, fast)
    intermodule_contacts(tree)
    tree.set("model", f"{robot_name(config)}_{topology}" + ("_fast" if fast else ""))
    tree.find("compiler").set("inertiafromgeom", "false")
    # A lighter visual model must have the same integration / constraint tolerances.
    tree.find("option").set("iterations", base.find("option").get("iterations"))
    if not fast:
        # Match the stand-alone studio lighting in multi-robot scenes, too.
        studio = scene(config)
        tree.remove(tree.find("visual"))
        tree.append(studio.find("visual"))
        assets, world = tree.find("asset"), tree.find("worldbody")
        for item in list(assets):
            if item.tag in ("texture", "material"):
                assets.remove(item)
        assets.extend(studio.find("asset"))
        for item in list(world):
            if item.tag in ("geom", "light"):
                world.remove(item)
        world.extend(item for item in studio.find("worldbody") if item.tag != "camera")
    return tree


def write_xml(path, root):
    ET.indent(root, space="  ")
    Path(path).write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8", newline="\n")


def load_model(topology="single", *, config=DEFAULT, fast=True, summary=None):
    """All controller-facing scenes use r0_... names, even for a single module."""
    import mujoco
    if topology not in TOPOLOGIES:
        raise ValueError(f"Unknown topology {topology}")
    if config == DEFAULT and summary is None:
        path = HERE / "swarms" / (topology + ("_fast.xml" if fast else ".xml"))
        return mujoco.MjModel.from_xml_path(str(path))
    if config not in CONFIGS:
        raise ValueError(config)
    base = ET.parse(HERE / robot_file(config)).getroot() if summary is None else robot(summary, config)
    tree = swarm_tree(base, config, topology, fast)
    tree.find("compiler").set("meshdir", (HERE / "meshes").as_posix())
    return mujoco.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))


def main(here=HERE, configs=CONFIGS, *, summary=None):
    if summary is None:
        summary = read_json(here / "inertia_summary.json")
    for key, digest in summary["mesh_sha256"].items():
        if sha256(here / "meshes" / (key + ".stl")) != digest:
            raise ValueError(f"Modified mesh {key}. Rebuild the assembly")
    pos = summary["geometry"]["sites"]
    if not all(math.isclose(np.linalg.norm(np.subtract(pos[a], pos[b])), U) for a, b in
               (("dock_left", "dock_right"), ("dock_front", "dock_rear"))):
        raise ValueError("Assembly pitch and swarm spacing differ")
    for config in configs:
        base = robot(summary, config)
        write_xml(here / robot_file(config), base)
        write_xml(here / ("scene.xml" if config == DEFAULT else f"scene_{config}.xml"), scene(config))
        if config == DEFAULT:
            (here / "swarms").mkdir(exist_ok=True)
            for name in TOPOLOGIES:
                for fast in (False, True):
                    path = here / "swarms" / (name + ("_fast.xml" if fast else ".xml"))
                    write_xml(path, swarm_tree(base, config, name, fast))
    print(f"{len(configs)} assemblies, {len(TOPOLOGIES)} topologies x 2 scenes")


if __name__ == "__main__":
    main()
