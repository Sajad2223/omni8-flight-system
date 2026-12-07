"""Offline wrench allocator and force-envelope study for the eight-rotor airframe."""
import argparse
import json
from itertools import combinations, product
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

G = 9.80665
ROOT = Path(__file__).resolve().parents[1]
# 75% entry in the AIR2216/KV880 + T1045 bench table at 16 V.
TABLE_THRUST_N = 0.888 * G
TABLE_DRAG_M = 0.13 / TABLE_THRUST_N


def rotor_map(design, drag_m, geometry=None, spin="design"):
    """Return FLU disk centres in metres, unit thrust directions and reaction arms."""
    geometry = geometry or design.get("primary_geometry", "ring")
    if geometry in ("cube", "cube-upright"):
        motors = sorted(design["cube"]["rotors"], key=lambda motor: motor["motor"])
        if [m["motor"] for m in motors] != list(range(1, design["rotor_count"] + 1)):
            raise ValueError("Cube motor numbering must be consecutive from M1.")
        if any(m["positive_spin"] not in ("CW", "CCW") for m in motors):
            raise ValueError("Cube spin labels must be CW or CCW.")
        position = np.array([m["center_mm"] for m in motors]) / 1000
        axes = np.array([m["axis_flu"] for m in motors])
        if not np.allclose(np.linalg.norm(axes, axis=1), 1., atol=1e-7):
            raise ValueError("Rotor axes in design.json must be unit vectors.")
        if geometry == "cube-upright":
            axes = axes * np.where(axes[:, 2] < 0., -1., 1.)[:, None]
        reaction_sign = np.array([1. if m["positive_spin"] == "CW" else -1. for m in motors])
        if spin == "all-cw":
            reaction_sign[:] = 1.
        elif spin == "all-ccw":
            reaction_sign[:] = -1.
        elif spin != "design":
            raise ValueError(f"Unknown rotor handedness {spin}")
        return position, axes, drag_m * reaction_sign
    if geometry != "ring":
        raise ValueError(f"Unknown geometry {geometry}")
    index = np.arange(design["rotor_count"])
    phi = np.deg2rad(design["first_azimuth_deg"] + index * design["azimuth_step_deg"])
    cant = np.deg2rad(design["cant_deg"])
    sign = (-1.) ** index
    radius = design["radius_mm"] / 1000
    height = design["height_offset_mm"] / 1000
    position = np.column_stack([radius * np.cos(phi), radius * np.sin(phi), height * sign])
    axis = np.column_stack([-sign * np.sin(cant) * np.sin(phi),
                            sign * np.sin(cant) * np.cos(phi), np.full(len(phi), np.cos(cant))])
    if spin == "all-cw":
        sign[:] = 1.
    elif spin == "all-ccw":
        sign[:] = -1.
    elif spin != "design":
        raise ValueError(f"Unknown rotor handedness {spin}")
    return position, axis, sign * drag_m


def effectiveness(design, drag_m=TABLE_DRAG_M, geometry=None, spin="design"):
    position, axis, reaction_arm = rotor_map(design, drag_m, geometry, spin)
    moment = np.cross(position, axis) + reaction_arm[:, None] * axis
    return np.vstack([axis.T, moment.T])  # N, N m per newton of rotor thrust


def allocate(matrix, wrench, lower, upper):
    """Return rotor forces and largest common margin to either limit; None if infeasible."""
    count = matrix.shape[1]
    identity = np.eye(count)
    ones = np.ones(count)
    # Maximise distance to the nearest limit in newtons, subject to exact wrench tracking.
    limits = np.vstack([np.column_stack([identity, ones]), np.column_stack([-identity, ones])])
    result = linprog(np.r_[np.zeros(count), -1.], A_ub=limits, b_ub=np.r_[upper, -lower],
                     A_eq=np.column_stack([matrix, np.zeros(6)]), b_eq=wrench,
                     bounds=[(None, None)] * count + [(0, None)], method="highs")
    if not result.success:
        if result.status == 2:
            return None
        raise RuntimeError(result.message)
    return result.x[:-1], result.x[-1]


def directional_headroom(matrix, trim, direction, lower, upper):
    """Maximum exact increment along a unit wrench direction, holding other axes fixed."""
    count = matrix.shape[1]
    result = linprog(np.r_[np.zeros(count), -1.], A_eq=np.column_stack([matrix, -direction]),
                     b_eq=trim, bounds=[*zip(lower, upper), (0, None)], method="highs")
    if not result.success:
        raise ValueError(result.message)
    return result.x[-1]


def force_sphere(matrix, lower, upper):
    """Radius of the largest origin-centred ball of achievable forces at exactly zero moment."""
    force, moment = matrix[:3], matrix[3:]
    if np.linalg.matrix_rank(moment) != 3:
        raise ValueError("Torque constraints must have rank three.")
    indices = range(matrix.shape[1])
    points = []
    # At a vertex of {Mt=0, lo<=t<=hi}, at most three rotor forces are free.
    # Enumerating a nonsingular 3-column basis also includes degenerate vertices.
    for free in combinations(indices, 3):
        basis = moment[:, free]
        if np.linalg.matrix_rank(basis) != 3:
            continue
        fixed = [i for i in indices if i not in free]
        limits = [pair for pair in zip(lower[fixed], upper[fixed])]
        fixed_values = np.array(list(product(*limits))).T
        free_values = np.linalg.solve(basis, -moment[:, fixed] @ fixed_values)
        inside = np.all((free_values >= lower[list(free), None] - 1e-8) &
                        (free_values <= upper[list(free), None] + 1e-8), axis=0)
        if np.any(inside):
            points.extend((force[:, fixed] @ fixed_values[:, inside] +
                           force[:, free] @ free_values[:, inside]).T)
    if not points or np.linalg.matrix_rank(np.array(points) - points[0]) < 3:
        return 0., None
    planes = ConvexHull(np.array(points)).equations
    distances = -planes[:, 3] / np.linalg.norm(planes[:, :3], axis=1)
    nearest = distances.argmin()
    return max(0., distances[nearest]), planes[nearest, :3]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spin", choices=("design", "all-cw", "all-ccw"), default="design",
                        help="spin for positive thrust viewed from the positive axis tip")
    parser.add_argument("--geometry", choices=("cube", "cube-upright", "ring"), help="default: primary aircraft in design.json")
    parser.add_argument("--mass", type=float, default=2.8, help="all-up mass in kg")
    parser.add_argument("--forward", type=float, default=TABLE_THRUST_N,
                        help="per-rotor positive bound in N (default: 16 V table, 75%% row)")
    parser.add_argument("--reverse-ratio", type=float,
                        help="hypothetical reverse/forward bound (default 0.7 cube, 0 otherwise)")
    parser.add_argument("--drag-arm", type=float, default=TABLE_DRAG_M, help="absolute Q/T in m")
    parser.add_argument("--cant", type=float, help="study-only cant angle override in degrees")
    parser.add_argument("--wrench", nargs=6, type=float, metavar=("FX","FY","FZ","MX","MY","MZ"),
                        help="also allocate this FLU force in N and moment in N m")
    parser.add_argument("--px4-geometry", action="store_true",
                        help="emit geometry-only PX4 airframe defaults for a clean SITL profile and exit")
    parser.add_argument("--motor-map", action="store_true", help="also print PX4 FRD geometry")
    args = parser.parse_args()
    design = json.loads((ROOT / "design.json").read_text())
    geometry = args.geometry or design.get("primary_geometry", "ring")
    if args.reverse_ratio is None:
        args.reverse_ratio = 0.7 if geometry == "cube" else 0.0
    scalars = [args.mass, args.forward, args.reverse_ratio, args.drag_arm]
    if not all(np.isfinite(scalars)) or min(scalars) < 0 or min(args.forward, args.mass) == 0:
        parser.error("mass and forward thrust must be positive; reverse ratio and drag arm must be nonnegative")
    if args.cant is not None:
        if geometry != "ring":
            parser.error("--cant is a ring mount parameter; select --geometry ring")
        if not 0 < args.cant < 90:
            parser.error("study cant must be between 0 and 90 degrees")
        design["cant_deg"] = args.cant
    matrix = effectiveness(design, args.drag_arm, geometry, args.spin)
    count = matrix.shape[1]
    if args.px4_geometry:
        print("# Geometry defaults for a clean PX4 v1.16.0 SITL profile.")
        print("# Force-to-command scale, output pins, neutral and failsafes require separate validation.")
        print("param set-default CA_AIRFRAME 7")
        print("param set-default CA_METHOD 0")
        print(f"param set-default CA_ROTOR_COUNT {count}")
        print("param set-default CA_R_REV", (1 << count) - 1 if args.reverse_ratio > 0 else 0)
        positions, axes, reaction_arm = rotor_map(design, args.drag_arm, geometry, args.spin)
        flip = np.array([1., -1., -1.])
        for i, (position, axis, k) in enumerate(zip(positions * flip, axes * flip, -reaction_arm)):
            values = [*position, *axis, k, 1.]
            for field, value in zip(("PX", "PY", "PZ", "AX", "AY", "AZ", "KM", "CT"), values):
                print(f"param set-default CA_ROTOR{i}_{field} {value:.7f}")
        return
    lower = np.full(count, -args.forward * args.reverse_ratio)
    upper = np.full(count, args.forward)
    trim = np.array([0., 0., args.mass * G, 0., 0., 0.])
    layout = f"ring at {design['cant_deg']} deg" if geometry == "ring" else geometry
    print(f"FLU, {layout}, spin {args.spin}, mass {args.mass:g} kg, bounds [{lower[0]:.4f}, {upper[0]:.4f}] N")
    print(f"Effectiveness rank {np.linalg.matrix_rank(matrix)}/6")
    sphere, direction = force_sphere(matrix, lower, upper)
    print(f"Zero-moment force sphere radius {sphere:.4f} N, equivalent all-attitude mass {sphere/G:.4f} kg.")
    if direction is not None:
        print("One limiting direction (FLU):", np.round(direction, 4))
    hover = allocate(matrix, trim, lower, upper)
    if hover is None:
        print("Level hover infeasible.")
    else:
        print("Level-hover thrusts [N]:", hover[0].round(4), f"common margin {hover[1]:.4f} N")
        for dimension, name in enumerate(("Fx [N]", "Fy [N]", "Fz [N]", "Mx [N m]", "My [N m]", "Mz [N m]")):
            step = np.eye(6)[dimension]
            negative = directional_headroom(matrix, trim, -step, lower, upper)
            positive = directional_headroom(matrix, trim, step, lower, upper)
            print(f"  {name:9} trim increment [{-negative:.4f}, {positive:.4f}]")
    if args.wrench:
        if not np.isfinite(args.wrench).all():
            parser.error("requested wrench must be finite")
        result = allocate(matrix, args.wrench, lower, upper)
        print("Requested wrench infeasible." if result is None else
              f"Requested wrench: thrusts {result[0].round(4)} N; common margin {result[1]:.4f} N")
    if args.motor_map:
        pos, axes, reaction_arm = rotor_map(design, args.drag_arm, geometry, args.spin)
        flip = np.array([1., -1., -1.])
        print("Motor, PX PY PZ [m], AX AY AZ, PX4 KM [m] (FRD)")
        for i, (p, a, k) in enumerate(zip(pos * flip, axes * flip, -reaction_arm)):
            print(f"M{i+1}", *(f"{x:+.6f}" for x in [*p, *a, k]))


if __name__ == "__main__":
    main()
