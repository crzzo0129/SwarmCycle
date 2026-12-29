"""Offline R1B sensitivity checks. Reads the reference JSONs, never accesses hardware.

Run with no arguments to print. --write regenerates only the local estimates.json.
"""
import argparse
import json
import math
from pathlib import Path


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OLD_REPORT = ROOT / "hardware/cad/cargo_support_verify/verification_report.json"
PARAMS = ROOT.parent / "simulation/dynamics/robot_params.json"
FIT_MASS = HERE.parent / "mass.json"


def support(robot_kg, cargo_kg, bump_mm, pad_n_per_mm, frame_n_per_mm=180.0):
    """Exact symmetric 2x2 spring model for ONE elevated corner and centred load.

    Moment balance requires equal forces on opposite corners. Deformation
    compatibility for four contacts gives 4*delta = k_eq * bump. At lift-off
    the unweighted diagonal is removed. This does not model dynamic stability.
    """
    weight = (4 * robot_kg + cargo_kg + 2.2) * 9.81
    stiffness = 1.0 / (1.0 / pad_n_per_mm + 1.0 / frame_n_per_mm)
    nominal = weight / 4.0
    delta = min(stiffness * bump_mm / 4.0, nominal)
    hi, lo = nominal + delta, nominal - delta
    if lo < 0 or not math.isclose(2 * (hi + lo), weight):
        raise ValueError("Contact force balance failed")
    # Reproduce the old two-interface split and lever arms for comparison only.
    moment = 0.5 * delta * 0.080
    return {
        "wheel_loads_N": [round(v, 1) for v in (hi, lo, lo, hi)],
        "two_contacts_only": lo == 0.0,
        "moment_per_interface_Nm": round(moment, 4),
        "equivalent_peel_N_by_assumed_arm_mm": {
            str(arm): round(moment * 1000 / arm, 1) for arm in (17, 20, 24, 25.5)
        },
    }


def load_review(old, model_mass):
    fixed = old["mechanics"]
    old_mass = fixed["assumptions"]["robot_mass_kg"]
    matched = 0
    diffs = []
    cases = []
    for case in fixed["cases"]:
        cargo = case["cargo_kg_per_unit"]
        bump = case["floor_bump_mm"]
        for name, k in (("elastomer_5mm_mount", 35.0), ("rigid_mount", 2500.0)):
            ref = support(old_mass, cargo, bump, k)
            archived = case[name]
            if (ref["wheel_loads_N"] == archived["wheel_loads_N"]
                    and ref["equivalent_peel_N_by_assumed_arm_mm"]["20"] == archived["magnet_peel_N"]):
                matched += 1
            else:
                diffs.append([cargo, bump, name])
            cases.append(dict(cargo_kg_per_2x2=cargo, bump_mm=bump, pad_N_mm=k,
                              **support(model_mass, cargo, bump, k)))
    if diffs or matched != 18:
        raise ValueError(f"Review changed archive before using these estimates. Matches {matched}, differences {diffs}")
    return {
        "archive_matches": matched,
        "archive_robot_kg": old_mass,
        "reference_flat_step_robot_kg": round(model_mass, 6),
        "unchanged_extra_mass_kg": 2.2,
        "reference_cases_mass_change_only": cases,
        "stiffness_sensitivity_20kg_5mm": [
            dict(pad_N_mm=k, **support(model_mass, 20, 5, k)) for k in (20, 35, 60)
        ],
    }


def electrical(params):
    # Constant 160-ohm coil and hypothetical 25 W load at 90% converter efficiency.
    # No duty-cycle, contact-force, runtime or thermal claims follow from the table.
    volts = (21.0, 22.2, 24.0, 25.2)
    coil_R = 24.0 / 0.15
    rows = []
    for v in volts:
        coil_i = v / coil_R
        supply_i = 25.0 / (0.90 * v)
        rows.append({
            "V": v, "within_ordered_PD_label_9_to_24V": 9 <= v <= 24,
            "coil_A_each": round(coil_i, 5), "coil_W_each": round(v * coil_i, 3),
            "two_coils_A": round(2 * coil_i, 4), "four_coils_A": round(4 * coil_i, 4),
            "hypothetical_25W_converter_input_A": round(supply_i, 4),
            "converter_plus_two_coils_A": round(supply_i + 2 * coil_i, 4),
            "converter_plus_four_coils_A": round(supply_i + 4 * coil_i, 4),
        })
    fly = params["actuators"]["flywheel_motor"]
    omega = fly["max_rad_s_flywheel_usable"]
    inertia = params["rotors_spin_inertia"]["If_eff_total"]
    return {
        "basis": "Estimates only, no hardware approval. Motor branches excluded from converter and coil currents.",
        "nominal_energy_Wh_one_pack": round(22.2 * 1.3, 2),
        "coil_assumed_ohm": coil_R,
        "converter_assumed_efficiency": 0.9,
        "dc_cases": rows,
        "brake_example_only": {
            "assumed_ohm": 2, "V": 25.2,
            "full_on_A": 25.2 / 2, "full_on_W": round(25.2**2 / 2, 2),
            "baseline_flywheel_inertia_kg_m2": inertia,
            "baseline_flywheel_rad_s": omega,
            "baseline_flywheel_stored_energy_J": round(0.5 * inertia * omega**2, 3),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="Replace local estimates.json")
    parser.add_argument("--robot-kg", type=float, help="Print a single-unit mass sensitivity case")
    args = parser.parse_args()
    if args.robot_kg is not None and (not math.isfinite(args.robot_kg) or args.robot_kg <= 0 or args.write):
        parser.error("--robot-kg requires a finite positive mass and cannot be used with --write")
    params = json.loads(PARAMS.read_text(encoding="utf-8"))
    old = json.loads(OLD_REPORT.read_text(encoding="utf-8"))
    fit = json.loads(FIT_MASS.read_text(encoding="utf-8"))
    mass = fit["after"]["mass_g"] / 1000
    out = {
        "inputs": [p.relative_to(ROOT if p.is_relative_to(ROOT) else ROOT.parent).as_posix() for p in (OLD_REPORT, PARAMS, FIT_MASS)],
        "power": electrical(params),
        "support": load_review(old, params["subsystems"]["full_robot"]["mass_kg"]),
        "fit_estimate_mass_only": {
            "robot_kg": round(mass, 6),
            "cargo_kg_per_2x2": 20, "bump_mm": 5, "pad_N_mm": 35,
            **support(mass, 20, 5, 35),
        },
    }
    if args.robot_kg is not None:
        out["custom_mass_only"] = {
            "robot_kg": args.robot_kg,
            "cargo_kg_per_2x2": 20, "bump_mm": 5, "pad_N_mm": 35,
            **support(args.robot_kg, 20, 5, 35),
        }
    data = json.dumps(out, indent=2, allow_nan=False) + "\n"
    if args.write:
        (HERE / "estimates.json").write_text(data, encoding="utf-8", newline="\n")
    else:
        print(data, end="")


if __name__ == "__main__":
    main()
