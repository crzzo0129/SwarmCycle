"""Rebuild, independently reopen, section and archive the complete editable kit."""
from __future__ import annotations

import argparse
from pathlib import Path
import subprocess

from . import assemblies,audit,build,catalog,compare,edit_tests,layout,publish


def create(folder):
    out = folder/"分体磁座_R1B"
    scratch = folder/"checks"
    if out.exists() or scratch.exists():
        raise FileExistsError("Choose a new output folder to preserve any existing parts.")
    scratch.mkdir(parents=True)
    layout.check_manifest()
    parts = catalog.catalogue()
    with build.session() as sw:
        build.batch(sw,parts,out,scratch)
        # Saving a new assembly may also refresh the referenced parts on disk.
        assemblies.run(sw,out,scratch)
        audit.review(sw,parts,out,scratch)
        edit_tests.functional(sw,out,scratch)
    compare.report(scratch)
    converter = Path(__file__).with_name("make_previews.ps1")
    subprocess.run(["powershell.exe","-NoProfile","-NonInteractive","-File",
                    str(converter),"-Folder",str(scratch/"shots")],check=True)
    publish.publish(out,scratch,folder/"SwarmCycle_R1B_editable_SW2025.zip")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("new_directory",type=Path)
    create(parser.parse_args().new_directory.resolve())

