"""Package the prebuilt training scenes and the Python modules needed to run them."""
from __future__ import annotations

import hashlib
from pathlib import Path
import re
import tempfile
from zipfile import ZIP_DEFLATED, ZipFile

from .mjcf import scene_files
from .model import HERE, ROOT, read_json, sha256

OUTPUT = ROOT / "outputs/SwarmCycle_training.zip"


def runtime_files():
    for folder, modules in {
        "control": ("__init__", "fit_balance", "fit_grid", "swarmcycle_controllers"),
        "control/rl": ("__init__", "swarmcycle_env", "train_ppo", "smoke_train"),
        "simulation": ("__init__",),
        "simulation/scripts": ("__init__", "compose_mjcf"),
        "simulation/r1b_fit": ("__init__", "model", "mjcf", "loads", "runtime", "run", "verify"),
        "simulation/swarmcycle": ("__init__", "model", "mjcf", "mass", "run", "verify"),
    }.items():
        for module in modules:
            yield ROOT / folder / (module + ".py")
    for name in ("README.md", "mass.md", "requirements.txt", "inertia_summary.json",
                 "verification_report.json", "dynamics_results.json"):
        yield HERE / name

    spec = read_json(HERE / "inertia_summary.json")
    fingerprint = sha256(HERE / "inertia_summary.json")
    for name in ("verification_report.json", "dynamics_results.json"):
        if read_json(HERE / name)["inertia_sha256"] != fingerprint:
            raise ValueError(f"Stale {name}. Rebuild and verify SwarmCycle.")
    for name, digest in spec["source_sha256"].items():
        if sha256(ROOT / name) != digest:
            raise ValueError(f"Changed source {name}. Rebuild and verify SwarmCycle.")
    for name in scene_files():
        if sha256(HERE / name) != spec["scene_sha256"][name]:
            raise ValueError(f"Stale scene {name}")
        yield HERE / name
    for name, digest in spec["mesh_sha256"].items():
        file = HERE / "meshes" / (name + ".stl")
        if sha256(file) != digest:
            raise ValueError(f"Stale mesh {name}")
        yield file


def main():
    OUTPUT.parent.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUTPUT.parent) as work:
        target = Path(work) / OUTPUT.name
        with ZipFile(target, "w", compression=ZIP_DEFLATED) as z:
            checks = []

            def put(name, data):
                z.writestr(name, data)
                checks.append(hashlib.sha256(data).hexdigest() + "  " + name)

            put("README.md", ("# SwarmCycle\n\n"
                              "[训练、回放及验证说明](simulation/swarmcycle/README.md)\n\n"
                              "在解压目录执行以下命令，检查训练环境。\n\n"
                              "~~~sh\npython -m pip install -r simulation/swarmcycle/requirements.txt\n"
                              "python -m control.rl.smoke_train\n~~~\n").encode())
            for file in runtime_files():
                data = file.read_bytes()
                if file.name == "mass.md":
                    # Keep hardware citations as paths. The source tree is not needed for training.
                    data = re.sub(r"\[([^\]]+)\]\(\.\./\.\./([^)]+)\)", r"\1（仓库内的 \2）",
                                  data.decode("utf-8")).encode()
                put(file.relative_to(ROOT).as_posix(), data)
            z.writestr("SHA256SUMS.txt", "\n".join(sorted(checks)) + "\n")
        with ZipFile(target) as z:
            if z.testzip() or len(set(z.namelist())) != len(checks) + 1:
                raise ValueError("Incomplete training archive")
        target.replace(OUTPUT)
    print(OUTPUT, OUTPUT.stat().st_size, "bytes")


if __name__ == "__main__":
    main()
