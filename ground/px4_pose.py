"""Pi-side pose controller for PX4 v1.16 ROS 2 bench integration."""
import argparse
import math
import time

from pose_link import PoseLink, PORT

GRAVITY = 9.80665
MAX_TILT_DEG = 6.0
MAX_TRACKING_ANGLE_DEG = 12.0
MAX_TARGET_ANGLE_STEP_DEG = 8.0
MAX_CAPTURE_M = 0.50
MAX_TARGET_STEP_M = 0.30
MAX_PD_ACCEL = 0.75
MAX_SAMPLE_AGE_S = 0.25
MAX_SAMPLE_SKEW_S = 0.10
MAX_STATUS_AGE_S = 1.0


def rpy_quaternion(angles_deg):
    r, p, y = (math.radians(value) / 2 for value in angles_deg)
    sr, sp, sy = map(math.sin, (r, p, y))
    cr, cp, cy = map(math.cos, (r, p, y))
    return [cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy]


def quaternion_distance_deg(q1, q2):
    """Shortest angular displacement, treating q and -q as the same orientation."""
    dot = abs(sum(a*b for a, b in zip(q1, q2)))
    return math.degrees(2 * math.acos(min(1.0, dot)))


def check_target_step(previous, current):
    if math.dist(previous[:3], current[:3]) > MAX_TARGET_STEP_M:
        raise ValueError("Position target step exceeds the bench limit")
    angle = quaternion_distance_deg(rpy_quaternion(previous[3:]), rpy_quaternion(current[3:]))
    if angle > MAX_TARGET_ANGLE_STEP_DEG:
        raise ValueError("Attitude target step exceeds the bench limit")


class OffboardSessionGate:
    """Prepare a lease outside Offboard; a loss in Offboard requires exit and reconnect."""

    def __init__(self):
        self.prepared = None
        self.blocked_through = 0
        self.awaiting_exit = False
        self.observed_outside = False

    def permits(self, session, offboard, healthy):
        latest = session or 0
        if offboard is False:
            self.observed_outside = True
            if self.awaiting_exit:
                self.blocked_through = max(self.blocked_through, latest)
                self.awaiting_exit = False
            self.prepared = session if healthy and latest > self.blocked_through else None
            return self.prepared is not None

        if (offboard is True and healthy and self.observed_outside
                and self.prepared is not None and session == self.prepared):
            return True

        if offboard is True or self.prepared is not None or self.awaiting_exit:
            self.awaiting_exit = True
            self.blocked_through = max(self.blocked_through, self.prepared or 0, latest)
        self.prepared = None
        self.observed_outside = False
        return False


def pose_setpoint(target, position, velocity, q, mass, force_scales, kp, kd, accel_limit):
    """Return WXYZ desired attitude and normalized FRD thrust, given NED estimates."""
    vectors = ((target, 6), (position, 3), (velocity, 3), (q, 4), (force_scales, 3))
    if any(len(v) != size or not all(map(math.isfinite, v)) for v, size in vectors):
        raise ValueError("Invalid pose, state, or force scales")
    if not all(math.isfinite(v) and v > 0 for v in (mass, *force_scales, kp, kd, accel_limit)):
        raise ValueError("Controller parameters must be finite and positive")
    if accel_limit > MAX_PD_ACCEL or math.dist(target[:3], position) > MAX_CAPTURE_M:
        raise ValueError("Pose or acceleration is outside the near-hover bench envelope")
    norm = math.hypot(*q)
    if not 0.98 <= norm <= 1.02:
        raise ValueError("Invalid attitude quaternion")
    measured = tuple(value/norm for value in q)
    desired = rpy_quaternion(target[3:])
    min_cosine = math.cos(math.radians(MAX_TILT_DEG))
    for attitude in (measured, desired):
        cosine = 1 - 2*(attitude[1]**2 + attitude[2]**2)
        if cosine < min_cosine - 1e-12:
            raise ValueError("Measured or requested tilt exceeds the near-hover bench limit")
    if quaternion_distance_deg(measured, desired) > MAX_TRACKING_ANGLE_DEG:
        raise ValueError("Target differs too far from measured orientation")
    w, x, y, z = measured
    accel = [kp*(goal-pos) - kd*vel for goal, pos, vel in zip(target[:3], position, velocity)]
    size = math.hypot(*accel)
    if size > accel_limit:
        accel = [value*accel_limit/size for value in accel]
    accel[2] -= GRAVITY
    # Columns of the FRD-to-NED rotation project world force into body axes.
    body_axes = ((1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)),
                 (2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x)),
                 (2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)))
    thrust = [mass * sum(a*b for a, b in zip(axis, accel)) / scale
              for axis, scale in zip(body_axes, force_scales)]
    if not all(math.isfinite(v) and abs(v) <= 1.0 for v in thrust):
        raise ValueError("Thrust outside calibrated command range")
    return desired, thrust


def run_ros(args):
    import rclpy
    from px4_msgs.msg import (OffboardControlMode, VehicleAttitude, VehicleAttitudeSetpoint,
                              VehicleLocalPosition, VehicleStatus)
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data

    def topic(direction, name, message):
        version = getattr(message, "MESSAGE_VERSION", 0)
        return f"/fmu/{direction}/{name}" + (f"_v{version}" if version else "")

    class PoseNode(Node):
        def __init__(self):
            super().__init__("omni_pose")
            self.link = PoseLink(args.port)
            self.samples = {}
            self.reference = None
            self.previous = None
            self.gate = OffboardSessionGate()
            self.last_state = ""
            for name, cls in (("vehicle_attitude", VehicleAttitude),
                              ("vehicle_local_position", VehicleLocalPosition),
                              ("vehicle_status", VehicleStatus)):
                def store(msg, key=name):
                    self.samples[key] = (msg, time.monotonic())
                self.create_subscription(cls, topic("out", name, cls), store, qos_profile_sensor_data)
            prefix = "" if args.fmu else "/omni/study"
            self.sp = self.create_publisher(VehicleAttitudeSetpoint, prefix + topic(
                "in", "vehicle_attitude_setpoint", VehicleAttitudeSetpoint), 1)
            self.mode = self.create_publisher(OffboardControlMode, prefix + topic(
                "in", "offboard_control_mode", OffboardControlMode), 1)
            self.link.start()
            self.create_timer(0.02, self.update)

        def state(self, label):
            if self.last_state != label:
                self.get_logger().info(label)
                self.last_state = label

        def calculate(self, sample, now, stamp):
            if sample is None:
                raise ValueError("Operator lease expired")
            if any(name not in self.samples for name in ("vehicle_local_position", "vehicle_attitude")):
                raise ValueError("Waiting for estimator")
            att, att_rx = self.samples["vehicle_attitude"]
            pos, pos_rx = self.samples["vehicle_local_position"]
            for msg, received in ((att, att_rx), (pos, pos_rx)):
                ages = (now - received, (stamp - msg.timestamp) * 1e-6,
                        (stamp - msg.timestamp_sample) * 1e-6)
                if not all(0 <= age <= MAX_SAMPLE_AGE_S for age in ages):
                    raise ValueError("Estimator sample stale or clocks unsynchronized")
            if abs(att.timestamp_sample - pos.timestamp_sample) * 1e-6 > MAX_SAMPLE_SKEW_S:
                raise ValueError("Attitude and position timestamps disagree")
            xyz = (pos.x, pos.y, pos.z)
            vel = (pos.vx, pos.vy, pos.vz)
            if not (pos.xy_valid and pos.z_valid and pos.v_xy_valid and pos.v_z_valid
                    and pos.heading_good_for_control):
                raise ValueError("Position, velocity, or heading invalid")
            session, pose = sample
            counters = (pos.xy_reset_counter, pos.z_reset_counter, pos.heading_reset_counter,
                        pos.vxy_reset_counter, pos.vz_reset_counter, att.quat_reset_counter)
            if self.reference is None or self.reference[0] != session:
                self.reference = (session, counters)
                self.previous = None
            if counters != self.reference[1]:
                raise ValueError("Estimator reference changed; a fresh operator session is required")
            quat, thrust = pose_setpoint(pose, xyz, vel, att.q, args.mass, args.force_per_unit,
                                        args.kp, args.kd, args.accel_limit)
            if self.previous is not None:
                check_target_step(self.previous, pose)
            self.previous = pose
            return quat, thrust

        def update(self):
            sample = self.link.read()
            session = sample[0] if sample else None
            now = time.monotonic()
            stamp = self.get_clock().now().nanoseconds // 1000
            offboard = None
            if "vehicle_status" in self.samples:
                status, received = self.samples["vehicle_status"]
                age = (stamp - status.timestamp) * 1e-6
                if 0 <= age <= MAX_STATUS_AGE_S and now - received <= MAX_STATUS_AGE_S:
                    offboard = status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            try:
                if offboard is None:
                    raise ValueError("Waiting for fresh vehicle status and synchronized clocks")
                quat, thrust = self.calculate(sample, now, stamp)
            except ValueError as exc:
                self.gate.permits(session, offboard, False)
                self.state(str(exc))
                return
            if args.fmu and not self.gate.permits(session, offboard, True):
                self.state("Wait for confirmed exit from Offboard, then start a new operator session")
                return
            mode = OffboardControlMode()
            mode.timestamp, mode.attitude = stamp, True
            self.mode.publish(mode)
            if args.fmu and not offboard:
                self.state("Request present; pilot selects Offboard separately")
                return
            desired = VehicleAttitudeSetpoint()
            desired.timestamp, desired.q_d, desired.thrust_body = stamp, quat, thrust
            self.sp.publish(desired)
            self.state("Publishing to FMU" if args.fmu else "Publishing shadow setpoints")

    rclpy.init()
    node = PoseNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mass", type=float, required=True, help="All-up mass in kg")
    parser.add_argument("--force-per-unit", nargs=3, type=float, required=True,
                        help="Newtons per normalized PX4 thrust unit on each FRD axis")
    parser.add_argument("--kp", type=float, default=1.0, help="Position gain in 1/s^2")
    parser.add_argument("--kd", type=float, default=1.6, help="Velocity gain in 1/s")
    parser.add_argument("--accel-limit", type=float, default=MAX_PD_ACCEL, help="PD acceleration cap in m/s^2 (maximum 0.75)")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--fmu", action="store_true", help="Publish to PX4 input topics for SITL or propeller-removed bench testing")
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.mass, *args.force_per_unit,
                                                    args.kp, args.kd, args.accel_limit)):
        parser.error("Controller parameters must be finite and positive")
    if args.accel_limit > MAX_PD_ACCEL:
        parser.error("PD acceleration limit exceeds the near-hover bench maximum of 0.75 m/s^2")
    run_ros(args)


if __name__ == "__main__":
    main()
