"""Generate a study airframe from design.json. Dimensions are in millimetres."""

import argparse
import csv
import json
from math import ceil, cos, pi, radians, sin
from pathlib import Path

import manifold3d as m
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
Z = np.array([0.0, 0.0, 1.0])
X = np.array([1.0, 0.0, 0.0])
Y = np.array([0.0, 1.0, 0.0])
APC_ZONES = ((109.0, 13.0), (141.0, 4.0))  # Radius and axial half-height (mm)
MOUNT_TO_DISK = 36.0  # Measure with selected prop and adapter
ARM_OD, ARM_ID, ARM_GAP = 12.0, 10.0, 0.45  # Square tube, total nominal fit clearance
GUARD_OD, GUARD_ID, GUARD_GAP = 5.0, 3.0, 0.35
HUB_T = 5.0
PRINT_DENSITY = 1.10  # g/cm³; placeholder for solid-volume budget
TUBE_DENSITY = 1.60  # g/cm³; replace with stock weight per metre


def unit(v):
    return v / np.linalg.norm(v)


def placement(direction, origin, across=None):
    """Return a rigid transform with local Z along direction."""
    w = unit(direction)
    if across is None:
        across = X if abs(w @ Z) > 0.99 else np.cross(Z, w)
    u = unit(across - w * (across @ w))
    return np.column_stack((u, np.cross(w, u), w, origin))


def box(dx, dy, dz, center):
    return m.Manifold.cube([dx, dy, dz], center=True).translate(center)


def member(a, b, size, square=False, across=None):
    length = np.linalg.norm(b - a)
    if square:
        base = box(size, size, length, (0, 0, length / 2))
    else:
        base = m.Manifold.cylinder(length, size / 2, circular_segments=40)
    return base.transform(placement(b - a, a, across))


def add(parts):
    return m.Manifold.batch_boolean(parts, m.OpType.Add)


def cut(solid, cuts):
    return m.Manifold.batch_boolean([solid] + cuts, m.OpType.Subtract)


def centered_octagon(radius, height):
    points = [[radius * cos(i * pi / 4), radius * sin(i * pi / 4)] for i in range(8)]
    return m.CrossSection([points]).extrude(height).translate([0, 0, -height / 2])


def upright_hole(x, y, diameter, z0=-12, z1=12):
    return member(np.array([x, y, z0]), np.array([x, y, z1]), diameter)


def hub(config):
    ring = centered_octagon(115, HUB_T) - centered_octagon(76, HUB_T + 2)
    # The four rails bridge the board posts to the ring and support the pack.
    rails = [ring]
    for s in (-1, 1):
        rails.extend(
            [box(17, 186, HUB_T, [s * 41, 0, 0]), box(166, 13, HUB_T, [0, s * 54, 0])]
        )
    holes = []
    for i in range(8):
        for radial in (88, 103):
            for tangent in (-13, 13):
                holes.append(upright_hole(radial, tangent, 3.4).rotate([0, 0, 45 * i]))
    for x in (-41, 41):
        for y in (-29, 29):
            holes.append(box(13.5, 3.5, 16, [x, y, 0]))
    holes.extend([upright_hole(-41, 54, 3.4), upright_hole(41, 54, 3.4)])
    p = config["board_mount_hole_spacing_mm"] / 2
    for x in (-p, p):
        for y in (-p, p):
            holes.append(upright_hole(x, y, 3.4))
    return cut(add(rails), holes)


def foot(shoulder, direction, sign):
    """A keyed motor-boom root bonds to a four-bolt hub flange."""
    tube, wall, depth = ARM_OD, 2.5, 24.0
    flange = box(27, 35, 4, [95.5, 0, sign * 4.5])
    socket_base = member(
        shoulder - 3 * direction, shoulder + 4 * direction, tube + 2 * wall, True
    )
    rib = m.Manifold.batch_hull([box(19, 14, 1, [96, 0, sign * 6]), socket_base])
    shell = member(
        shoulder - 3 * direction, shoulder + depth * direction, tube + 2 * wall, True
    )
    bore = member(shoulder, shoulder + (depth + 1) * direction, tube + ARM_GAP, True)
    holes = [upright_hole(x, y, 3.4, -35, 35) for x in (88, 103) for y in (-13, 13)]
    return cut(add([shell, flange, rib]), [bore] + holes)


def pod(flange, normal, shoulder, d, clock_axis):
    # Clock the motor so the 19 mm pair lies on the local radial line.
    plate = member(flange - 4.8 * normal, flange, 35.0)
    boss = member(shoulder - 24 * d, shoulder + 3 * d, ARM_OD + 5, True)
    bridge = m.Manifold.batch_hull(
        [
            member(shoulder + 2 * d, shoulder + 3 * d, ARM_OD + 5, True),
            member(flange - 4.8 * normal, flange - 3.8 * normal, 26.0),
        ]
    )
    cuts = [
        member(shoulder - 25 * d, shoulder, ARM_OD + ARM_GAP, True),
        member(flange - 30 * normal, flange + normal, 7.6),
        member(flange, flange + 38 * normal, 33.75),
    ]
    locations = [flange + i * clock_axis for i in (-9.5, 9.5)]
    locations += [flange + i * np.cross(normal, clock_axis) for i in (-8.0, 8.0)]
    for p in locations:
        cuts.extend(
            [
                member(p - 30 * normal, p + normal, 3.4),
                member(p - 32 * normal, p - 4.8 * normal, 6.2),
            ]
        )
    return cut(add([plate, boss, bridge]), cuts)


def guard_node(center, dirs):
    outer = [m.Manifold.sphere(7, 28).translate(center)]
    bores = []
    for d in dirs:
        outer.append(member(center, center + 21 * d, 9.5))
        bores.append(member(center + 6 * d, center + 22 * d, GUARD_OD + GUARD_GAP))
    return cut(add(outer), bores)


def deck(pc, spacing):
    """Thin web carrier with individual Pi holes or solid tape pad for Pixhawk."""
    top = 3.0
    rails = []
    for x in (-spacing, spacing):
        rails.append(box(9, 2 * spacing + 9, top, [x, 0, 0]))
    # End rails span both pairs of stack posts, with bridges into the centre.
    for y in (-spacing, spacing):
        rails.append(box(2 * spacing + 9, 9, top, [0, y, 0]))
    for x in (-29, 29):
        rails.append(box(9, 2 * spacing + 3, top, [x, 0, 0]))
    if pc:
        for y in (-24.5, 24.5):
            rails.append(box(65, 9, top, [0, y, 0]))
    else:
        rails.append(box(90, 49, top, [0, 0, 0]))
    holes = [
        upright_hole(x, y, 3.4)
        for x in (-spacing, spacing)
        for y in (-spacing, spacing)
    ]
    if pc:
        holes += [upright_hole(x, y, 2.8) for x in (-29, 29) for y in (-24.5, 24.5)]
    return cut(add(rails), holes)


def as_mesh(solid):
    mesh = solid.to_mesh()
    return trimesh.Trimesh(
        vertices=mesh.vert_properties[:, :3],
        faces=mesh.tri_verts,
        process=True,
        validate=False,
    )


def generate(config, out, upright=False):
    out.mkdir(parents=True, exist_ok=True)
    printdir = out / "stl"
    printdir.mkdir(exist_ok=True)
    prop_r = config["clearance_prop_diameter_mm"] / 2
    visual_zones = ((prop_r, 0.6),) if upright else APC_ZONES
    guard_h = config["cube"]["guard_coordinate_mm"]
    p = config["board_mount_hole_spacing_mm"] / 2
    scene = trimesh.Scene()
    solids = []
    parts, stock, elements, rotors, joint_meshes = {}, {}, [], [], []
    figures = {"rods": [], "rotors": []}

    def show(name, solid, color):
        mesh = as_mesh(solid)
        if not name.startswith("swept_prop"):
            solids.append((name, solid, np.asarray(solid.bounding_box()).reshape(2, 3)))
        mesh.visual.face_colors = color
        scene.add_geometry(mesh, node_name=f"{name}_{len(scene.geometry)+1:03d}")
        return mesh

    def part(name, solid, orientation=None):
        joint_meshes.append(show(name, solid, [66, 101, 116, 255]))
        if name in parts:
            parts[name][0] += 1
            return
        oriented = solid if orientation is None else solid.transform(orientation)
        mesh = as_mesh(oriented)
        assert (
            mesh.is_watertight and mesh.is_winding_consistent and mesh.body_count == 1
        ), name
        assert np.all(mesh.extents < 256), (name, mesh.extents)
        mesh.apply_translation(-mesh.bounds[0])
        mesh.export(printdir / (name + ".stl"))
        # Read the delivered STL back as a separate check on quantization.
        reread = trimesh.load_mesh(printdir / (name + ".stl"))
        assert (
            reread.is_watertight and reread.is_volume and reread.body_count == 1
        ), name
        parts[name] = [1, float(solid.volume() / 1000), mesh.extents.tolist()]

    def tube(name, a, b, od, inner, square=False, kind="guard", spliced=False):
        """a and b are the blind ends of the pockets. Leave 0.4 mm at each end."""
        d = unit(b - a)
        if spliced:
            # Two halves allow final assembly between fixed, blind sockets.
            middle = (a + b) / 2
            sleeve = member(middle - 20 * d, middle + 20 * d, 8.5) - member(
                middle - 21 * d, middle + 21 * d, od + GUARD_GAP
            )
            orient = placement(d, np.zeros(3))[:, :3].T
            part("cage_splice", sleeve, np.column_stack((orient, np.zeros(3))))
            tube(name + "_half", a, middle, od, inner)
            tube(name + "_half", middle, b, od, inner)
            return
        a, b = a + 0.4 * d, b - 0.4 * d
        wall = member(a, b, od, square) - member(a - d, b + d, inner, square)
        length = np.linalg.norm(b - a)
        stock.setdefault(name, []).append(length)
        figures["rods"].append((a, b, kind))
        elements.append((name, a, b, (od / 2) * (2**0.5 if square else 1)))
        show(name, wall, [60, 76, 79, 255] if square else [102, 128, 112, 255])

    # Four integral cage sockets sit beyond the motor foot bolt pattern. Their
    # radial centreline is at z=0, between the upper and lower rotor disks.
    hub_base = hub(config)
    for az in (45, 135, 225, 315):
        spine = box(20, 9, HUB_T, [113, 0, 0])
        socket = 117 * X + 2.5 * Z
        d = unit(guard_h * 2**0.5 * X - socket)
        sleeve = member(socket - 4 * d, socket + 21 * d, 9.5)
        hole = member(socket, socket + 22 * d, GUARD_OD + GUARD_GAP)
        hub_base = hub_base + ((spine + sleeve) - hole).rotate([0, 0, az])
    part("hub", hub_base)
    # Step the four upper posts inward below the propeller tip region.
    # The main board, Pi and Pixhawk retain their original locations.
    upper_p = 40.0
    part("pi_deck", deck(True, upper_p).translate([0, 0, 62.5]))
    part("pixhawk_deck", deck(False, upper_p).translate([0, 0, 98.5]))
    board_width, board_height = config["board_width_mm"], config["board_height_mm"]
    show(
        "ESC board outline",
        box(board_width, board_height, 1.6, [0, 0, 28.3]),
        [34, 102, 73, 255],
    )
    for px in (-5.8, 5.8):
        for py in (-36, -16, 16, 36):
            show(
                "Reservoir capacitor",
                member(np.array([px, py, 15.0]), np.array([px, py, 27.5]), 10.0),
                [68, 75, 76, 255],
            )
    for py in (-25.7, 25.7):
        show(
            "Converter envelope",
            box(20.3, 40.6, 7.6, [0, py, 36.9]),
            [89, 100, 99, 255],
        )
    # Reserved for a mechanically isolated bus shunt, supports, lugs and boots.
    show("Shunt service volume", box(96, 30, 22, [0, 54, -23]), [198, 177, 131, 110])
    # Position Pi using its asymmetric hole pattern, USB ports facing +X.
    show("Pi 5 board outline", box(85, 56, 1.6, [10, 0, 70.8]), [49, 138, 90, 255])
    show("Pixhawk 4", box(84, 44, 12, [0, 0, 108]), [47, 54, 58, 255])
    show("Battery pack allowance", box(138, 47, 36, [0, 0, -21.5]), [153, 108, 67, 255])
    for sx in (-1, 1):
        for sy in (-1, 1):
            outer = np.array([sx * p, sy * p, 0.0])
            inner = np.array([sx * upper_p, sy * upper_p, 0.0])
            # Two separate screw stacks; the short bridge ties them together.
            ends = [member(q + 42.1 * Z, q + 46.1 * Z, 9.0) for q in (outer, inner)]
            holes = [member(q + 41.1 * Z, q + 47.1 * Z, 3.4) for q in (outer, inner)]
            part("avionics_post_adapter", cut(m.Manifold.batch_hull(ends), holes))
            for q, za, zb in [
                (outer, 2.5, 27.5),
                (outer, 29.1, 42.1),
                (inner, 46.1, 61.0),
                (inner, 64.0, 97.0),
            ]:
                show(
                    "Insulated post",
                    member(q + za * Z, q + zb * Z, 6),
                    [155, 153, 141, 255],
                )

    # Each rotor is fed from a hub sector on the motor-body side of its disk.
    # The patterns avoid a lower arm crossing its own disk during its climb.
    root_angles = (
        [45, 90, 135, 180, 225, 270, 315, 0]
        if upright
        else [45, 90, 180, 135, 225, 270, 0, 315]
    )
    installation = []
    for rotor, az in zip(config["cube"]["rotors"], root_angles, strict=True):
        idx = rotor["motor"]
        disk = np.asarray(rotor["center_mm"], dtype=float)
        normal = np.asarray(rotor["axis_flu"], dtype=float)
        assert abs(np.linalg.norm(normal) - 1) < 1e-6
        if upright and normal[2] < 0:
            normal = -normal
        sign = int(np.sign(disk[2]))
        radial = unit(disk - Z * disk[2])
        clock_axis = unit(radial - (radial @ normal) * normal)
        face = disk - MOUNT_TO_DISK * normal
        root_dir = cos(radians(az)) * X + sin(radians(az)) * Y
        yaw = placement(Z, np.zeros(3), root_dir)[:, :3]
        root = 98 * root_dir + sign * 15 * Z
        end = face - 29 * clock_axis - 11 * normal
        arm = unit(end - root)
        style = (idx - 1) % (2 if upright else 4) + 1
        foot_rotation = np.diag([1, sign, sign]) @ yaw.T
        base = foot(yaw.T @ root, yaw.T @ arm, sign).rotate([0, 0, az])
        part(
            f"arm_foot_type{style}", base, np.column_stack((foot_rotation, np.zeros(3)))
        )
        pod_rotation = placement(-normal, np.zeros(3), clock_axis)[:, :3].T
        part(
            f"motor_pod_type{style}",
            pod(face, normal, end, arm, clock_axis),
            np.column_stack((pod_rotation, np.zeros(3))),
        )
        tube(f"arm_type{style}", root, end, ARM_OD, ARM_ID, True, "arm")
        show(f"motor_{idx}", member(face, disk - 4 * normal, 31.75), [57, 59, 67, 255])
        show(
            f"swept_prop_{idx}_"
            + ("T1045_260mm" if upright else "APC11_pitched_envelope"),
            add(
                [
                    member(disk - h * normal, disk + h * normal, 2 * radius)
                    for radius, h in visual_zones
                ]
            ),
            [209, 111, 74, 110] if sign == 1 else [65, 149, 196, 110],
        )
        rotors.append((disk, normal))
        figures["rotors"].append((disk, normal, sign, idx))
        installation.append(
            [idx, style, "top" if sign > 0 else "bottom", az, *disk, *normal]
        )
    with (out / "arm_installation.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "motor",
                "arm_pod_foot_type",
                "hub_face",
                "hub_sector_deg_from_x_toward_y",
                "disk_x_mm",
                "disk_y_mm",
                "disk_z_mm",
                "axis_x",
                "axis_y",
                "axis_z",
            ]
        )
        writer.writerows(installation)
    corners = [
        guard_h * np.array(pair, dtype=float)
        for pair in ([1, 1, 0], [-1, 1, 0], [-1, -1, 0], [1, -1, 0])
    ]
    for i, mid in enumerate(corners):
        neighbor = corners[(i + 1) % 4]
        along = unit(neighbor - mid)
        back = unit(corners[i - 1] - mid)
        spoke = unit(mid)
        part("cage_tee", guard_node(mid, [Z, -Z, unit(117 * spoke + 2.5 * Z - mid)]))
        socket = 117 * spoke + 2.5 * Z
        stay = unit(mid - socket)
        tube("cage_stay", socket, mid - 6 * stay, GUARD_OD, GUARD_ID, spliced=True)
        for sign in (-1, 1):
            corner = mid + sign * guard_h * Z
            part("cage_corner", guard_node(corner, [along, back, -sign * Z]))
            tube(
                "cage_edge",
                corner + 6 * along,
                neighbor + sign * guard_h * Z - 6 * along,
                GUARD_OD,
                GUARD_ID,
                spliced=i in (0, 2),
            )
            tube(
                "cage_post",
                mid + sign * 6 * Z,
                corner - sign * 6 * Z,
                GUARD_OD,
                GUARD_ID,
            )
    # Modelled hardware must assemble without solid intersections. Nominal
    # mating faces are allowed to touch. Wiring, straps and net are not solids.
    for index, (name, solid, bounds) in enumerate(solids):
        for other, other_solid, other_bounds in solids[index + 1 :]:
            overlap = np.minimum(bounds[1], other_bounds[1]) - np.maximum(
                bounds[0], other_bounds[0]
            )
            if np.all(overlap > 1e-5):
                collision = (solid ^ other_solid).volume()
                assert collision < 0.02, (name, other, collision)
    write_results(
        out,
        config,
        guard_h,
        parts,
        stock,
        elements,
        rotors,
        joint_meshes,
        scene,
        figures,
        upright,
    )


def mesh_gap(meshes, rotors, radius, half_height=0.0):
    # Distance to the closed disk or finite cylinder is 1-Lipschitz. A triangle with centroid c
    # and circum-bound rho cannot approach closer than distance(c)-rho.
    # Refine only ambiguous triangles until the global bracket is 0.5 mm.
    def distances(points, origin, axis):
        offset = points - origin
        signed = offset @ axis
        radial = np.linalg.norm(offset - signed[:, None] * axis, axis=1)
        return np.hypot(
            np.maximum(0, np.abs(signed) - half_height), np.maximum(0, radial - radius)
        )

    tolerance = 0.5
    best = float("inf")
    for origin, axis in rotors:
        for mesh in meshes:
            triangles = mesh.triangles
            while len(triangles):
                centres = triangles.mean(axis=1)
                gap = distances(centres, origin, axis)
                best = min(best, float(gap.min()))
                rho = np.linalg.norm(triangles - centres[:, None, :], axis=2).max(
                    axis=1
                )
                refine = triangles[gap - rho < best - tolerance]
                if not len(refine):
                    break
                a, b, c = refine.transpose(1, 0, 2)
                ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
                triangles = np.concatenate(
                    [
                        np.stack(t, axis=1)
                        for t in [(a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)]
                    ]
                )
    return best - tolerance


def clearance_check(r, guard_h, elements, rotors, joint_meshes):
    # Finite disks and outer rod radii. Each 0.5 mm sample step receives a
    # half-step error allowance via the 1-Lipschitz point-to-disk distance.
    gaps = {"arm": 1e5, "cage": 1e5}
    for name, a, b, rad in elements:
        spacing = 0.5
        count = ceil(np.linalg.norm(b - a) / spacing) + 1
        pts = np.linspace(a, b, count)
        for o, n in rotors:
            v = pts - o
            norm_dist = v @ n
            radial = np.linalg.norm(v - norm_dist[:, None] * n, axis=1)
            distance = (
                np.hypot(norm_dist, np.maximum(0, radial - r)).min() - rad - spacing / 2
            )
            key = "arm" if name.startswith("arm_") else "cage"
            gaps[key] = min(gaps[key], distance)
    between = min(
        np.linalg.norm(a - b) - 2 * r
        for i, (a, _) in enumerate(rotors)
        for b, _ in rotors[i + 1 :]
    )
    face_gaps = [
        guard_h - abs(o[k]) - r * np.sqrt(1 - axis[k] ** 2)
        for o, axis in rotors
        for k in range(3)
    ]
    print_gap = mesh_gap(joint_meshes, rotors, r)
    # The gap between disk support intervals along any unit vector is a
    # conservative separating distance. Try their normals and centre line.
    pair_gaps = []
    for i, (a, na) in enumerate(rotors):
        for b, nb in rotors[i + 1 :]:
            delta = a - b
            pair_gaps.append(
                max(
                    abs(delta @ u)
                    - r
                    * (
                        np.linalg.norm(np.cross(na, u))
                        + np.linalg.norm(np.cross(nb, u))
                    )
                    for u in (unit(delta), na, nb)
                )
            )
    return {
        "disk_diameter_checked_mm": 2 * r,
        "planar_net_nominal_min_clearance_mm": round(min(face_gaps), 2),
        "arm_tube_lower_bound_clearance_mm": round(gaps["arm"], 2),
        "cage_tube_lower_bound_clearance_mm": round(gaps["cage"], 2),
        "disk_to_disk_sphere_bound_mm": round(between, 2),
        "disk_to_disk_support_bound_mm": round(min(pair_gaps), 2),
        "printed_joint_to_disk_lower_bound_mm": round(print_gap, 2),
    }


def apc_profile_check(scene, rotors, guard_h):
    # Aggregate envelope of the 51 manufacturer stations, see README.
    zones = APC_ZONES
    all_meshes = {}
    for node in scene.graph.nodes_geometry:
        transform, key = scene.graph[node]
        mesh = scene.geometry[key].copy()
        mesh.apply_transform(transform)
        all_meshes[node] = mesh
    static_gap = float("inf")
    core_gap = float("inf")
    face_gap = float("inf")
    pair_gap = float("inf")
    for i, (centre, axis) in enumerate(rotors):
        others = [
            mesh
            for name, mesh in all_meshes.items()
            if not name.startswith(("swept_prop_", f"motor_{i+1}_"))
        ]
        core = [
            mesh
            for name, mesh in all_meshes.items()
            if name.startswith(
                (
                    "Insulated post",
                    "Pixhawk 4",
                    "Pi 5",
                    "Shunt service",
                    "Battery pack",
                    "Converter",
                    "Reservoir",
                    "ESC board",
                )
            )
        ]
        for radius, height in zones:
            static_gap = min(
                static_gap, mesh_gap(others, [(centre, axis)], radius, height)
            )
            core_gap = min(core_gap, mesh_gap(core, [(centre, axis)], radius, height))
            face_gap = min(
                face_gap,
                np.min(
                    guard_h
                    - np.abs(centre)
                    - radius * np.sqrt(1 - axis**2)
                    - height * np.abs(axis)
                ),
            )
        for b, nb in rotors[i + 1 :]:
            delta = centre - b

            def support(v, normal):
                return max(
                    r * np.linalg.norm(np.cross(normal, v)) + h * abs(normal @ v)
                    for r, h in zones
                )

            pair_gap = min(
                pair_gap,
                max(
                    abs(delta @ v) - support(v, axis) - support(v, nb)
                    for v in (unit(delta), axis, nb)
                ),
            )
    build_runout_flex = 6.0
    return {
        "inner_radius_and_half_height_mm": zones[0],
        "outer_radius_and_half_height_mm": zones[1],
        "stationary_hardware_and_other_motors_mm": round(static_gap, 2),
        "core_electronics_post_envelopes_mm": round(core_gap, 2),
        "ideal_taut_net_mm": round(face_gap, 2),
        "other_rotor_swept_profile_mm": round(pair_gap, 2),
        "assumed_runout_installation_flex_per_rotor_mm": build_runout_flex,
        "stationary_hardware_residual_mm": round(static_gap - build_runout_flex, 2),
        "ideal_net_residual_before_net_deflection_mm": round(
            face_gap - build_runout_flex, 2
        ),
        "rotor_pair_residual_mm": round(pair_gap - 2 * build_runout_flex, 2),
    }


def write_results(
    out,
    cfg,
    guard_h,
    parts,
    stock,
    elements,
    rotors,
    joint_meshes,
    scene,
    figures,
    upright,
):
    r = cfg["clearance_prop_diameter_mm"] / 2
    with (out / "parts.csv").open("w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(
            [
                "part",
                "quantity",
                "solid_volume_each_cm3",
                "width_mm",
                "depth_mm",
                "height_mm",
            ]
        )
        for k, (count, v, ext) in parts.items():
            wr.writerow([k, count, round(v, 2), *[round(x, 2) for x in ext]])
    tube_mass = 0.0
    with (out / "tube_cut_list.csv").open("w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["part", "qty", "section", "OD_mm", "ID_mm", "cut_mm", "both_ends"])
        for k, ls in stock.items():
            assert np.ptp(ls) < 0.001
            arm = k.startswith("arm_")
            od, inner = (ARM_OD, ARM_ID) if arm else (GUARD_OD, GUARD_ID)
            tube_mass += (
                sum(ls)
                * (od**2 - inner**2)
                * (1 if arm else pi / 4)
                * TUBE_DENSITY
                / 1000
            )
            wr.writerow(
                [
                    k,
                    len(ls),
                    "square" if arm else "round",
                    od,
                    inner,
                    round(ls[0], 1),
                    "square cut",
                ]
            )
    mass_print = sum(c * v for c, v, _ in parts.values()) * PRINT_DENSITY
    summary = {
        "variant": "upright" if upright else "mixed",
        "visual_prop_envelope": (
            "260 mm T1045 disk with 1.2 mm display thickness"
            if upright
            else "279.4 mm APC 11-inch candidate, bounded pitched profile"
        ),
        "disk_diameter_checked_mm": 2 * r,
        "guard_half_side_mm": guard_h,
        "outer_joint_bounds_mm": [2 * (guard_h + 7)] * 3,
        **clearance_check(r, guard_h, elements, rotors, joint_meshes),
        "printed_solid_volume_budget_g": round(mass_print, 1),
        "tube_mass_estimate_g": round(tube_mass, 1),
        "print_types": len(parts),
        "printed_count": sum(p[0] for p in parts.values()),
    }
    assert (
        min(
            summary[k]
            for k in (
                "disk_to_disk_support_bound_mm",
                "printed_joint_to_disk_lower_bound_mm",
                "arm_tube_lower_bound_clearance_mm",
                "cage_tube_lower_bound_clearance_mm",
                "planar_net_nominal_min_clearance_mm",
            )
        )
        > 0
    )
    if not upright:
        alternative = clearance_check(
            279.4 / 2, guard_h, elements, rotors, joint_meshes
        )
        alternative["pitched_blade_profile"] = apc_profile_check(scene, rotors, guard_h)
        summary["APC_11x5p5R_fit_study"] = alternative
    # Add the six removable mesh panels as translucent grid strips in the
    # assembly viewer. The fabric's deflection is a physical test input.
    for k in range(3):
        tangents = [u for u in range(3) if u != k]
        for side in (-1, 1):
            strips = []
            for along, cross in [tangents, tangents[::-1]]:
                for t in np.arange(-guard_h + 6.0, guard_h, 12.5):
                    centre = np.zeros(3)
                    centre[k] = side * guard_h
                    centre[cross] = t
                    ext = np.full(3, 0.55)
                    ext[along] = 2 * guard_h
                    strip = trimesh.creation.box(extents=ext)
                    strip.apply_translation(centre)
                    strips.append(strip)
            panel = trimesh.util.concatenate(strips)
            panel.visual.face_colors = [106, 130, 126, 65]
            scene.add_geometry(panel, node_name=f"Removable net {k} {side}")
    (out / "checks.json").write_text(json.dumps(summary, indent=2) + "\n")
    # glTF uses metres; fabrication STL files and all tabulated numbers use mm.
    scene.apply_scale(0.001)
    (out / "assembly.glb").write_bytes(scene.export(file_type="glb"))
    reopened = trimesh.load_scene(out / "assembly.glb")
    assert len(reopened.graph.nodes_geometry) == len(scene.geometry)
    assert np.allclose(
        reopened.extents, np.array(summary["outer_joint_bounds_mm"]) / 1000, atol=0.001
    )
    write_plot(out, figures, r, guard_h, upright)
    print(json.dumps(summary, indent=2))


def write_plot(out, figures, r, guard_h, upright):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    plt.rcParams.update({"font.size": 9, "axes.titlesize": 11})
    fig = plt.figure(figsize=(11, 5.7), layout="constrained")
    ax3 = fig.add_subplot(121, projection="3d")
    ax = fig.add_subplot(122)
    colors = {1: "#bb6339", -1: "#417da2"}
    for a, b, kind in figures["rods"]:
        x, y, z = np.stack([a, b]).T
        color, lw = ("#304754", 2.8) if kind == "arm" else ("#678575", 1.1)
        ax3.plot(x, y, z, color=color, lw=lw)
        ax.plot(x, y, color=color, lw=lw)
    angles = np.arange(9) * pi / 4
    hx, hy = 115 * np.cos(angles), 115 * np.sin(angles)
    ax.fill(hx, hy, fc="#48606b", ec="#304754")
    ax3.add_collection3d(
        Poly3DCollection(
            [np.column_stack((hx, hy, np.zeros(9)))],
            facecolors="#48606b",
            edgecolors="#304754",
        )
    )
    ax.add_patch(plt.Rectangle((-60, -60), 120, 120, fc="#648c78", ec="white", lw=0.8))
    ax.text(0, 0, "PCB", ha="center", va="center", color="white", fontsize=8)
    # One back face is shown with a coarsened grid for legibility.
    g = guard_h
    for t in np.linspace(-g, g, 17):
        ax3.plot([-g, -g], [t, t], [-g, g], lw=0.3, color="#95a8a4", alpha=0.6)
        ax3.plot([-g, -g], [-g, g], [t, t], lw=0.3, color="#95a8a4", alpha=0.6)
    for o, n, s, i in figures["rotors"]:
        u = unit(np.cross(n, Z))
        v = np.cross(n, u)
        t = np.linspace(0, 2 * pi, 121)
        circular = np.cos(t)[:, None] * u + np.sin(t)[:, None] * v
        zones = ((r, 0.6),) if upright else APC_ZONES
        outline = m.CrossSection()
        for radius, half_height in zones:
            edge = o + radius * circular
            low, high = edge - half_height * n, edge + half_height * n
            # Both lips show the axial thickness in the isometric view. Each
            # projected cylinder has a convex silhouette in the plan view.
            ax3.plot(*low.T, color=colors[s], lw=0.6, alpha=0.65)
            patch = Poly3DCollection(
                [high],
                facecolors=colors[s],
                edgecolors=colors[s],
                linewidths=0.7,
                alpha=0.19,
            )
            ax3.add_collection3d(patch)
            outline += m.CrossSection.hull_points(np.vstack((low[:, :2], high[:, :2])))
        for contour in outline.to_polygons():
            ax.fill(
                contour[:, 0], contour[:, 1], fc=colors[s], ec=colors[s], alpha=0.42
            )
        ax.text(
            *(o[:2] + s * 18 * unit(o[:2])),
            str(i),
            ha="center",
            va="center",
            weight="bold",
            fontsize=11,
        )
    ax3.set_box_aspect([1, 1, 1])
    limit = guard_h + 10
    ax3.set(xlim=(-limit, limit), ylim=(-limit, limit), zlim=(-limit, limit))
    ax3.set_axis_off()
    ax3.view_init(25, -59)
    if upright:
        fig.suptitle("Upright cube  ·  T1045 260 mm propeller disk", weight="bold")
        ax3.set_title("Nominal sweep · 1.2 mm display thickness")
    else:
        fig.suptitle(
            "Mixed-axis cube  ·  APC 11 × 5.5 reversible candidate", weight="bold"
        )
        ax3.set_title(
            "Ø218 × 26 mm core · Ø282 × 8 mm outer sweep"
        )
    ax.set_aspect("equal")
    ax.set(
        xlim=(-g - 20, g + 20),
        ylim=(-g - 20, g + 20),
        xlabel="Body x (mm)",
        ylabel="Body y (mm)",
    )
    ax.spines[["top", "right"]].set_visible(False)
    ax.set_title("Top view · upper/lower motor pairs")
    fig.legend(
        handles=[
            Line2D([], [], color=colors[1], lw=5, label="Upper rotor"),
            Line2D([], [], color=colors[-1], lw=5, label="Lower rotor"),
            Line2D([], [], color="#678575", lw=2, label="Cage tube"),
        ],
        loc="outside lower center",
        ncol=3,
        frameon=False,
    )
    fig.savefig(out / "layout.png", dpi=180, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--upright",
        action="store_true",
        help="Build the alternative with all positive axes facing upward",
    )
    parser.add_argument(
        "--output", type=Path, help="Override the variant output directory"
    )
    args = parser.parse_args()
    config = json.loads((ROOT / "design.json").read_text())
    generate(
        config,
        args.output
        or ROOT / "mechanical" / ("cube_upright" if args.upright else "cube"),
        args.upright,
    )
