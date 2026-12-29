"""Run with the repository Python on Windows and SOLIDWORKS 2025."""
from __future__ import annotations
import argparse
import contextlib
import gc
from pathlib import Path
import time
import traceback
import win32com.client as com

from . import catalog, relations
from .native import Part


@contextlib.contextmanager
def session():
    # DispatchEx, never close/reconfigure an existing editing session.
    sw = com.DispatchEx("SldWorks.Application")
    if sw.UserControl or sw.GetDocumentCount or sw.Visible:
        raise RuntimeError("An isolated SOLIDWORKS instance is required.")
    original = {i:sw.GetUserPreferenceToggle(i) for i in (9,10,249)}
    command = sw.CommandInProgress
    try:
        sw.CommandInProgress = True
        for k in original:
            sw.SetUserPreferenceToggle(k, False)
        yield sw
    finally:
        for k,v in original.items():
            sw.SetUserPreferenceToggle(k,v)
        sw.CommandInProgress = command
        if not sw.GetDocumentCount and not sw.UserControl:
            sw.ExitApp()


def make_one(sw, spec, out, scratch):
    doc = sw.NewDocument(sw.GetUserPreferenceStringValue(8),0,0.,0.)
    if doc is None:
        raise RuntimeError("New part was not created")
    try:
        part = Part(sw,doc)
        catalog.build_solid(part,spec.key)
        links = relations.apply(part)
        part.set_color(spec.color)
        part.props({"图号":spec.key,"名称":spec.name,"系列":"SwarmCycle R1B 分体磁座",
                    "分组":spec.folder[3:],"修改提示":spec.detail,"常改尺寸":spec.target,
                    "装配使用数":spec.qty,"单位":"mm","状态":"几何试配，未经实物或强度验证"})
        bodies = doc.GetBodies2(0,False) or []
        if len(bodies)!=spec.bodies or not doc.Parameter(spec.target):
            raise RuntimeError((spec.key,len(bodies),spec.target))
        part.finish(out/spec.path)
        return f"{part.count} features, {len(part.sketches)} sketches, {links} links"
    finally:
        sw.CloseDoc(doc.GetTitle)


def batch(sw, specs, out, scratch):
    failures = []
    for spec in specs:
        then = time.monotonic()
        try:
            status = make_one(sw,spec,out,scratch)
            print(f"OK {spec.key} {time.monotonic()-then:.1f}s {status}",flush=True)
        except Exception:
            failures.append(spec.key)
            traceback.print_exc()
        gc.collect()
    if failures:
        raise RuntimeError("Check: "+", ".join(failures))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("ids",nargs="*")
    args = parser.parse_args()
    specs = [s for s in catalog.catalogue() if not args.ids or s.key in args.ids]
    if not specs or set(args.ids)-{x.key for x in specs}:
        parser.error("Unknown part ID")
    if any((args.out/s.path).exists() for s in specs):
        parser.error("Generate into a fresh output folder to retain existing designs.")
    with session() as sw:
        batch(sw, specs, args.out.resolve(),None)


if __name__=="__main__":
    main()
