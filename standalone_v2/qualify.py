"""Find worst-direction hover authority with measured asymmetric motor and moment limits."""
import argparse
import itertools
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parent
GRAVITY = 9.80665


def force_ball(matrix: np.ndarray, low: np.ndarray, high: np.ndarray, torque: np.ndarray) -> float:
    """Find the largest origin-centred force sphere achievable at the specified torque."""
    force, moment = matrix[:3], matrix[3:]
    points = []

    # A vertex of the box constrained by three moment equations has at most three free motors.
    for free in itertools.combinations(range(8), 3):
        fixed = [index for index in range(8) if index not in free]
        free = list(free)
        basis = moment[:, free]
        if np.linalg.matrix_rank(basis) != 3:
            continue
        clamped = np.array(list(itertools.product(*zip(low[fixed], high[fixed])))).T
        interior = np.linalg.solve(basis, torque[:, None] - moment[:, fixed] @ clamped)
        valid = np.all((interior >= low[free, None] - 1e-8) & (interior <= high[free, None] + 1e-8), axis=0)
        if valid.any():
            points.extend((force[:, free] @ interior[:, valid] + force[:, fixed] @ clamped[:, valid]).T)

    vertices = np.asarray(points)
    if len(vertices) < 4 or np.linalg.matrix_rank(vertices - vertices[0]) < 3:
        return 0.0
    planes = ConvexHull(vertices).equations
    distances = -planes[:, -1] / np.linalg.norm(planes[:, :3], axis=1)
    return max(0.0, float(np.min(distances)))


def assess(cal: dict, reserve: float) -> dict:
    """Test static force at all eight corners of the requested body-moment box."""
    geometry = json.loads((ROOT / "mechanical/geometry.json").read_text())
    rotors, motors = geometry["rotors"], cal["motor"]
    if len(motors) != 8 or len(rotors) != 8:
        raise ValueError("Eight motors required")
    if not math.isfinite(reserve) or reserve < 0:
        raise ValueError("Reserve must be finite and nonnegative")

    cg = np.asarray(cal["cg_m"], dtype=float)
    torque = np.asarray(cal["max_torque_nm"], dtype=float)
    mass = float(cal["mass_kg"])
    if cg.shape != (3,) or torque.shape != (3,) or not np.isfinite(cg).all():
        raise ValueError("CG and torque each require three finite coordinates")
    if not np.isfinite(torque).all() or np.any(torque < 0) or not math.isfinite(mass) or mass <= 0:
        raise ValueError("Invalid torque bounds or mass")

    axes = np.array([rotor["axis_flu"] for rotor in rotors])
    positions = np.array([rotor["center_mm"] for rotor in rotors]) * 0.001 - cg
    drag = np.array([motor["drag_m"] for motor in motors], dtype=float)
    if not np.isfinite(drag).all() or np.any(drag < 0):
        raise ValueError("Reaction-torque arm must be a finite nonnegative magnitude")
    spin = np.array([1 if rotor["positive_spin"] == "CW" else -1 for rotor in rotors])
    moments = np.cross(positions, axes) + (spin * drag)[:, None] * axes
    matrix = np.vstack([axes.T, moments.T])
    low = np.array([motor["force_n"][0] for motor in motors], dtype=float)
    high = np.array([motor["force_n"][-1] for motor in motors], dtype=float)
    if not np.isfinite(low).all() or not np.isfinite(high).all() or np.any(low > 0) or np.any(high <= 0):
        raise ValueError("Each motor needs a finite signed force interval including neutral")

    zero_moment = force_ball(matrix, low, high, np.zeros(3))
    bounded = zero_moment
    if torque.any():
        corners = {tuple(sign * torque) for sign in itertools.product((-1, 1), repeat=3)}
        bounded = min(force_ball(matrix, low, high, np.array(corner)) for corner in corners)
    required = mass * GRAVITY * (1 + reserve)
    return {
        "wrench_rank": int(np.linalg.matrix_rank(matrix)),
        "mass_kg": mass,
        "target_force_n": required,
        "zero_moment_ball_n": zero_moment,
        "simultaneous_moment_box_nm": torque.tolist(),
        "simultaneous_force_ball_n": bounded,
        "maximum_mass_at_reserve_kg": bounded / GRAVITY / (1 + reserve),
        "passes_static_criterion": bool(bounded >= required),
    }


def main() -> None:
    cli = argparse.ArgumentParser(description=__doc__)
    modes = cli.add_mutually_exclusive_group(required=True)
    modes.add_argument("--calibration", type=Path, help="Measured aircraft JSON from the provisioning tools")
    modes.add_argument("--example", action="store_true", help="Illustrative assumptions only")
    cli.add_argument("--reserve", type=float, default=0.25, help="Additional fraction above gravity")
    args = cli.parse_args()
    if args.example:
        calibration = {
            "cg_m": [0, 0, 0], "mass_kg": 2.6, "max_torque_nm": [0.2, 0.2, 0.2],
            "motor": [dict(drag_m=0.015, force_n=[-8.4, 12.0]) for _ in range(8)],
        }
    else:
        try:
            calibration = json.loads(args.calibration.read_text())
        except (OSError, ValueError) as error:
            cli.error(str(error))
    try:
        result = assess(calibration, args.reserve)
    except (KeyError, IndexError, ValueError, TypeError) as error:
        cli.error(f"Invalid aircraft data: {error}")
    print(json.dumps({"source": "illustrative" if args.example else "user calibration", **result}, indent=2))
    print("Static check only. Measured bus current, bounded reversal delay and structural tests also apply.")


if __name__ == "__main__":
    main()
