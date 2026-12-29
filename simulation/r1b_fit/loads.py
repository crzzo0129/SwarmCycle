"""Connector reaction at an ideal dock. No attraction or break threshold is assumed."""
from __future__ import annotations

import math

import mujoco as mj
import numpy as np

from .model import NORMALS


def weld_wrench(model, data, equality, site):
    """Reaction on the owner of site, about the site, in world axes.

    Isolate one weld's rows, including the rotational Jacobian. The three
    angular multipliers alone are not a physical moment. Pull back through
    J^T, rotate the root's local moment, then translate it to the interface.
    """
    if not data.eq_active[equality]:
        return np.zeros(3), np.zeros(3)
    mask = ((data.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY)
            & (data.efc_id == equality))
    if mask.sum() != 6:
        raise ValueError(f"Expected six active rows for dock {equality}")
    g = np.empty(model.nv)
    mj.mj_mulJacTVec(model, data, g, np.where(mask, data.efc_force, 0.))
    root = model.body_rootid[model.site_bodyid[site]]
    adr = model.body_dofadr[root]
    force = g[adr:adr+3]
    moment = data.xmat[root].reshape(3, 3) @ g[adr+3:adr+6]
    arm = data.site_xpos[site] - data.xpos[root]
    return force, moment - np.cross(arm, force)


def dock_reading(model, data, equality, site, other):
    """Positive axial = tension. Shear/bending are magnitudes, twist is signed."""
    force, moment = weld_wrench(model, data, equality, site)
    axis, sign = NORMALS[model.site(site).name.rsplit("_", 1)[-1]]
    frame = data.site_xmat[site].reshape(3, 3)
    f = frame.T @ force
    t = frame.T @ moment
    i, j = (axis + 1) % 3, (axis + 2) % 3
    return dict(closed=int(data.eq_active[equality]),
                separation_mm=1000 * float(np.linalg.norm(data.site_xpos[site] - data.site_xpos[other])),
                axial_N=float(sign * f[axis]), shear_N=math.hypot(f[i], f[j]),
                bend_Nm=math.hypot(t[i], t[j]), twist_Nm=float(sign * t[axis]))


def record_docks(model, data, links, row):
    readings = [dock_reading(model, data, *link) for link in links]
    for k, sample in enumerate(readings):
        row.update({f"dock{k}_{name}": value for name, value in sample.items()})
    axial = [d["axial_N"] for d in readings]
    row.update(max_tension_N=max(0., max(axial)), max_compression_N=max(0., -min(axial)),
               max_shear_N=max(d["shear_N"] for d in readings),
               max_bend_Nm=max(d["bend_Nm"] for d in readings),
               max_twist_Nm=max(abs(d["twist_Nm"]) for d in readings))
