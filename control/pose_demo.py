"""Run a closed-loop, six-degree-of-freedom numerical bench on a laptop."""
import argparse
import json

import numpy as np
from scipy.spatial.transform import Rotation

from authority import G, ROOT, TABLE_THRUST_N, allocate, effectiveness

# Simulation assumptions only. Replace with measured inertia, thrust lag, and load data.
INERTIA = np.array([0.095, 0.095, 0.160])  # principal moments, kg m²
DT = 0.01
THRUST_TIME_CONSTANT = 0.08


def rest_to_rest(t, duration):
    """Quintic unit displacement and its first two time derivatives."""
    u = np.clip(t / duration, 0., 1.)
    p = u**3 * (10 - 15*u + 6*u**2)
    v = 30 * u**2 * (1-u)**2 / duration
    a = 60 * u * (1-u) * (1-2*u) / duration**2
    return p, v, a


def simulate(target_position, target_attitude, mass, seconds, geometry=None, reverse_ratio=None,
             spin="design", forward=TABLE_THRUST_N, invert=False, trace=None):
    """Start in level hover; track a pose step or roll through inversion and then translate."""
    design = json.loads((ROOT / "design.json").read_text())
    geometry = geometry or design.get("primary_geometry", "ring")
    if reverse_ratio is None:
        reverse_ratio = 0.7 if geometry == "cube" else 0.0
    matrix = effectiveness(design, geometry=geometry, spin=spin)
    lower = np.full(matrix.shape[1], -forward * reverse_ratio)
    upper = np.full(matrix.shape[1], forward)
    thrust_response = 1 - np.exp(-DT / THRUST_TIME_CONSTANT)
    gravity = np.array([0., 0., -G])
    trim = allocate(matrix, np.r_[-mass * gravity, np.zeros(3)], lower, upper)
    if trim is None:
        raise ValueError("Initial level hover is infeasible under the assumed rotor limits.")
    thrust, min_margin = trim
    position, velocity, omega = np.zeros((3, 3))
    attitude = Rotation.identity()
    max_error = 0.
    checkpoints = [45., 90., 135., 175.]
    if invert and trace is not None:
        trace.update(checkpoints=[], roll_drift_m=0., reversal_counts=np.zeros(len(thrust), dtype=int))
        last_sign = np.sign(thrust)
    for tick in range(round(seconds / DT)):
        t = tick * DT
        if invert:
            roll, roll_rate, roll_accel = rest_to_rest(t, .45 * seconds)
            desired_rotation = Rotation.from_rotvec([np.pi * roll, 0., 0.])
            # Desired body angular rates are expressed in the current body frame.
            relative = attitude.inv() * desired_rotation
            desired_rate = relative.apply([np.pi * roll_rate, 0., 0.])
            desired_alpha = relative.apply([np.pi * roll_accel, 0., 0.]) - np.cross(omega, desired_rate)
            move, move_rate, move_accel = rest_to_rest(t - .50 * seconds, .20 * seconds)
            desired_accel = (target_position * move_accel + 3.0 * (target_position * move - position)
                             + 3.2 * (target_position * move_rate - velocity))
        else:
            desired_rotation = target_attitude
            desired_rate = np.zeros(3)
            desired_alpha = np.zeros(3)
            desired_accel = 3.0 * (target_position - position) - 3.2 * velocity
        # Use the measured attitude to express world force in body axes.
        force = attitude.inv().apply(mass * (desired_accel - gravity))
        attitude_error = (attitude.inv() * desired_rotation).as_rotvec()
        torque = (INERTIA * (13. * attitude_error + 6. * (desired_rate - omega) + desired_alpha)
                  + np.cross(omega, INERTIA * omega))
        request = np.r_[force, torque]
        answer = allocate(matrix, request, lower, upper)
        if answer is None:
            tilt = np.rad2deg(np.arccos(np.clip(attitude.as_matrix()[2, 2], -1., 1.)))
            raise ValueError(f"Command is outside the simultaneous envelope at t={t:.2f} s, measured tilt {tilt:.2f} deg.")
        thrust_target, margin = answer
        min_margin = min(margin, min_margin)
        max_error = max(max_error, np.max(np.abs(matrix @ thrust_target - request)))
        thrust += thrust_response * (thrust_target - thrust)
        actual = matrix @ thrust
        accel = attitude.apply(actual[:3]) / mass + gravity
        alpha = (actual[3:] - np.cross(omega, INERTIA * omega)) / INERTIA
        attitude = attitude * Rotation.from_rotvec((omega + 0.5 * DT * alpha) * DT)
        position += DT * velocity + 0.5 * DT**2 * accel
        velocity += DT * accel
        omega += DT * alpha
        if invert and trace is not None:
            if t + DT <= .50 * seconds:
                trace["roll_drift_m"] = max(trace["roll_drift_m"], float(np.linalg.norm(position)))
            sign = np.sign(thrust)
            trace["reversal_counts"] += sign * last_sign < 0.
            last_sign = np.where(sign == 0., last_sign, sign)
            tilt = np.rad2deg(np.arccos(np.clip(attitude.as_matrix()[2, 2], -1., 1.)))
            while checkpoints and tilt >= checkpoints[0]:
                trace["checkpoints"].append((checkpoints.pop(0), t + DT, tilt, np.linalg.norm(position), margin))
    end_attitude = Rotation.from_rotvec([np.pi, 0., 0.]) if invert else target_attitude
    angle_error = np.rad2deg((attitude.inv() * end_attitude).magnitude())
    return position, attitude, angle_error, min_margin, max_error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", choices=("step", "invert"), default="step",
                        help="pose step or smooth 180-degree in-place roll followed by inverted translation")
    parser.add_argument("--forward", type=float, default=TABLE_THRUST_N, help="assumed positive limit per rotor [N]")
    parser.add_argument("--position", nargs=3, metavar=("X","Y","Z"), type=float,
                        default=[.25, .10, .15], help="target world FLU position change [m]")
    parser.add_argument("--rpy", nargs=3, metavar=("ROLL","PITCH","YAW"), type=float,
                        help="target attitude [deg], Rz(yaw) Ry(pitch) Rx(roll)")
    parser.add_argument("--spin", choices=("design", "all-cw", "all-ccw"), default="design")
    parser.add_argument("--geometry", choices=("cube", "cube-upright", "ring"), help="default: primary aircraft in design.json")
    parser.add_argument("--reverse-ratio", type=float, help="hypothetical reverse/forward bound (default 0.7 cube, 0 otherwise)")
    parser.add_argument("--mass", type=float, default=2.8, help="all-up mass [kg]")
    parser.add_argument("--seconds", type=float, help="simulation duration (default 6 s step, 18 s invert)")
    args = parser.parse_args()
    invert = args.trajectory == "invert"
    if invert and args.rpy is not None:
        parser.error("the inversion trajectory fixes the final roll at 180 degrees")
    args.rpy = args.rpy if args.rpy is not None else [5., -3., 8.]
    if args.seconds is None:
        args.seconds = 18. if invert else 6.
    if not np.isfinite([args.mass, args.seconds, args.forward, *args.position, *args.rpy]).all():
        parser.error("numeric inputs must be finite")
    if min(args.forward, args.mass) <= 0 or args.seconds < DT:
        parser.error("forward limit and mass must be positive, and duration must cover at least one simulation step")
    if args.reverse_ratio is not None and (not np.isfinite(args.reverse_ratio) or args.reverse_ratio < 0):
        parser.error("reverse ratio must be finite and nonnegative")
    target = np.array(args.position)
    desired_rotation = Rotation.from_euler("xyz", args.rpy, degrees=True)
    trace = {}
    try:
        position, attitude, angle_error, margin, residual = simulate(
            target, desired_rotation, args.mass, args.seconds, args.geometry, args.reverse_ratio, args.spin,
            args.forward, invert, trace)
    except ValueError as error:
        parser.exit(2, f"{error}\n")
    for requested, t, tilt, drift, room in trace.get("checkpoints", []):
        print(f"{requested:.0f} deg checkpoint at {t:.2f} s: tilt {tilt:.2f} deg, "
              f"distance from origin {drift:.3f} m, command headroom {room:.3f} N")
    if invert:
        print(f"Peak position drift during roll/settling {trace['roll_drift_m']:.4f} m; "
              f"modelled thrust sign crossings per motor {trace['reversal_counts'].tolist()}.")
    print("Final FLU position [m]", position.round(4))
    print("Final roll, pitch, yaw [deg]", attitude.as_euler("xyz", degrees=True).round(4))
    print(f"Position error {np.linalg.norm(position-target):.5f} m; attitude error {angle_error:.5f} deg.")
    print(f"Smallest command-to-limit margin {margin:.4f} N; "
          f"max allocation residual over force/moment components {residual:.2e} (N or N m).")


if __name__ == "__main__":
    main()
