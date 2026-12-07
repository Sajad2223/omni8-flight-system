"""Estimate the installed mass and upright hover energy from the design and bench data."""
import argparse
import json
from math import isfinite
from pathlib import Path

ROOT = Path(__file__).resolve().parent
# Isolated original AIR2216/KV880 + T1045 at 16 V: thrust gf, ESC input W.
# Only the rows below the published 1.2 kgf propeller limit are used.
T1045 = [(435, 56), (527, 73.6), (608, 89.6), (702, 108.8), (888, 152), (1076, 196.8)]
# Installed grams, excluding frame/tubes/hardware (computed below).
MASS_BUDGET = {
    "8 stock motors incl. supplied wires": (504, 536),
    "4S 5.2 Ah pack envelope reference": (416.5, 456.5),
    "Pixhawk 4 in case": (31.2, 48.5),
    "Pi 5, cooling, storage": (65, 85),
    "Populated board, regulators, headers, caps": (110, 200),
    "First-article harness, connectors, bars, shunt, fuses and support": (400, 500),
    "Receiver, optical markers, antenna mounts": (20, 50),
    "Net, adhesive, screws, straps and posts": (130, 270),
}
# Per-aircraft propeller and retention allowances in grams. The stock T1045
# includes its self-tightening hub. APC lists 0.81 oz per 11-inch propeller.
# Allow 5–12 g per position for unweighed retention hardware.
PROPULSION_OPTIONS = {
    "cube": ("8 APC 11x5.5R-RH with prototype retention", 8*(22.96+5), 8*(22.96+12)),
    "cube_upright": ("8 stock T1045 propellers", 136, 136),
}


def motor_power(thrust_gf):
    for (lo, watts_lo), (hi, watts_hi) in zip(T1045, T1045[1:]):
        if lo <= thrust_gf <= hi:
            return watts_lo + (watts_hi-watts_lo) * (thrust_gf-lo)/(hi-lo)
    return None


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--mass", type=float, default=2.8, help="Upright hover study mass in kg")
    cli.add_argument("--capacity", type=float, default=5.2, help="Nominal 4S capacity in Ah")
    cli.add_argument("--usable", type=float, default=0.80, help="Fraction of nominal Wh usable")
    cli.add_argument("--avionics", type=float, default=20, help="Combined battery-side avionics watts")
    args = cli.parse_args()
    if (not all(map(isfinite, (args.mass, args.capacity, args.usable, args.avionics))) or
            min(args.mass, args.capacity) <= 0 or not 0 < args.usable <= 1 or args.avionics < 0):
        cli.error("Mass and capacity must be positive, usable fraction in (0,1], avionics watts nonnegative")
    geometry = json.loads((ROOT / "design.json").read_text())
    nominal_voltage = geometry["battery_cells_series"] * 3.7
    usable_wh = nominal_voltage * args.capacity * args.usable
    for variant in ("cube", "cube_upright"):
        checks = json.loads((ROOT / "mechanical" / variant / "checks.json").read_text())
        structure = checks["printed_solid_volume_budget_g"] + checks["tube_mass_estimate_g"]
        description, low, high = PROPULSION_OPTIONS[variant]
        mass_bounds = [structure + sum(item[i] for item in MASS_BUDGET.values()) + prop_mass
                       for i, prop_mass in enumerate((low, high))]
        print(f"{variant} ({description}): estimated installed mass "
              f"{mass_bounds[0]/1000:.2f}–{mass_bounds[1]/1000:.2f} kg")
    rows = geometry["cube"]["rotors"]
    sum_axis_z = sum(abs(rotor["axis_flu"][2]) for rotor in rows)
    print(f"All-upward mounts, {args.mass:g} kg and {usable_wh:.1f} Wh assumed usable:")
    for retained in (1.0, 0.85):
        rotor_gf = 1000 * args.mass / (sum_axis_z * retained)
        watts = motor_power(rotor_gf)
        if watts is None:
            print(f"  {retained:.0%} thrust retained: {rotor_gf:.0f} gf outside table; no estimate")
            continue
        total_w = len(rows) * watts + args.avionics
        print(f"  {retained:.0%} thrust retained: {rotor_gf:.0f} gf/rotor equivalent, "
              f"{total_w:.0f} W, {total_w / nominal_voltage:.1f} A at {nominal_voltage:g} V, "
              f"{60 * usable_wh / total_w:.1f} min")
    diameter = geometry["clearance_prop_diameter_mm"]
    half_side = geometry["cube"]["disk_coordinate_mm"]
    print(f"At rotor centre coordinates ±{half_side:g} mm, conservative adjacent sphere gaps "
          f"are {2*half_side-diameter:.1f} mm for T1045 and {2*half_side-279.4:.1f} mm for 11-inch props.")
    print("Reversible thrust and reverse power curves are unmeasured; mixed-cube energy is unknown.")


if __name__ == "__main__":
    main()
