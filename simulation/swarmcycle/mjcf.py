"""Compile the current SwarmCycle scenes, with identical physics for training and playback."""
from simulation.r1b_fit.mjcf import TOPOLOGIES, main as generate
from .model import CONFIGS, DEFAULT, HERE, read_json, sha256


def scene_files():
    yield "SwarmCycle.xml"
    yield "scene.xml"
    for name in TOPOLOGIES:
        for suffix in (".xml", "_fast.xml"):
            yield f"swarms/{name}{suffix}"


def load_model(topology="single", *, config=DEFAULT, fast=True, summary=None):
    import mujoco
    if config not in CONFIGS or topology not in TOPOLOGIES:
        raise ValueError(f"Unknown SwarmCycle configuration: {config}/{topology}")
    if summary is not None:
        raise ValueError("SwarmCycle uses the prebuilt assembly")
    spec = read_json(HERE / "inertia_summary.json")
    name = "swarms/" + topology + ("_fast.xml" if fast else ".xml")
    if sha256(HERE / name) != spec["scene_sha256"][name]:
        raise ValueError(f"SwarmCycle scene differs from the recorded assembly: {name}")
    for key, expected in spec["mesh_sha256"].items():
        if fast and key != "wheel_tire_collision":
            continue
        if sha256(HERE / "meshes" / (key + ".stl")) != expected:
            raise ValueError(f"SwarmCycle mesh differs from the recorded assembly: {key}")
    return mujoco.MjModel.from_xml_path(str(HERE / name))
