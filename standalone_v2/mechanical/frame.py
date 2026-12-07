"""Build the V2 printed structure, stock schedule, GLB assembly, and clearance measurements."""

import argparse
import csv
import json
from itertools import combinations, product
from math import cos, pi, sin
from pathlib import Path

import manifold3d as m
import numpy as np
import trimesh
from shapely.geometry import MultiPoint, Polygon, box as footprint_box

from propeller import (
    HUB_THICK,
    mesh,
    propeller,
    screening,
    static_aero,
    fit_articles,
    interface_view,
)

HERE = Path(__file__).resolve().parent
Z, X = np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])
DECK_T = 4.2
ARM_OD, ARM_ID = 10.0, 8.0
GUARD_OD, GUARD_ID = 5.0, 3.0
COLORS = dict(
    print=[45, 107, 118, 255],
    carbon=[53, 62, 72, 255],
    board=[36, 128, 84, 255],
    motor=[86, 89, 92, 255],
    guard=[100, 137, 119, 255],
    pack=[186, 131, 66, 255],
    CW=[197, 100, 49, 255],
    CCW=[68, 129, 186, 255],
    metal=[154, 161, 162, 255],
)


def unit(a):
    return a / np.linalg.norm(a)


def basis(n, across=None):
    n = unit(n)
    if across is None:
        across = X if abs(n @ Z) > 0.99 else np.cross(Z, n)
    x = unit(across - n * (n @ across))
    return np.column_stack([x, np.cross(n, x), n])


def join(shapes):
    return m.Manifold.batch_boolean(shapes, m.OpType.Add)


def box(size, centre):
    return m.Manifold.cube(size, center=True).translate(centre)


def bar(a, b, width, square=False):
    a, b = np.asarray(a), np.asarray(b)
    d = b - a
    h = np.linalg.norm(d)
    s = (
        box([width, width, h], [0, 0, h / 2])
        if square
        else m.Manifold.cylinder(h, width / 2, circular_segments=48)
    )
    return s.transform(np.column_stack((basis(d), a)))


def polygon_plate(r, h, n=8):
    vertices = [[r * cos(2 * pi * i / n), r * sin(2 * pi * i / n)] for i in range(n)]
    return m.CrossSection([vertices]).extrude(h).translate(-h * Z / 2)


def vertical_hole(x, y, diameter):
    return bar([x, y, -35], [x, y, 35], diameter)


def arm_root(p, d, sign):
    """Detachable boom socket with two through bolts and a moulded locating dowel."""
    z = sign * (DECK_T / 2 + 1.9)
    flange = box([22, 32, 3.8], [92, 0, z])
    seat = bar(p - 2.8 * d, p + 3 * d, 14.8, True)
    connecting = m.Manifold.batch_hull(
        [seat, box([17, 14, 1], [92, 0, sign * (DECK_T / 2 + 3.0)])]
    )
    body = flange + connecting + bar(p - 3 * d, p + 22 * d, 14.8, True)
    peg = bar([97, 0, sign * 0.35], [97, 0, sign * (DECK_T / 2 + 0.5)], 3.05)
    return (
        body
        + peg
        - bar(p, p + 23 * d, 10.45, True)
        - vertical_hole(90, -11, 3.4)
        - vertical_hole(90, 11, 3.4)
    )


def motor_pod(face, n, socket, d, radial):
    disc = bar(face - 4.8 * n, face, 35)
    seat = bar(socket - 22 * d, socket + 3 * d, 14.8, True)
    web = m.Manifold.batch_hull(
        [
            bar(socket + 2 * d, socket + 3 * d, 14.8, True),
            bar(face - 4.8 * n, face - 3.9 * n, 26),
        ]
    )
    body = (
        disc
        + seat
        + web
        - bar(socket - 23 * d, socket, 10.45, True)
        - bar(face - 32 * n, face + 2 * n, 8.0)
        - bar(face, face + 40 * n, 31)
    )
    for offset, axis in ((9.5, radial), (8, np.cross(n, radial))):
        for s in (-1, 1):
            c = face + s * offset * axis
            body -= bar(c - 33 * n, c + n, 3.4)
            body -= bar(c - 33 * n, c - 4.8 * n, 6.5)
    return body


def guard_node(centre, directions):
    body = m.Manifold.sphere(6.5, circular_segments=28).translate(centre)
    for d in directions:
        body += bar(centre, centre + 24 * d, 8.7)
    for d in directions:
        body -= bar(centre + 5.8 * d, centre + 25 * d, 5.4)
    return body


def gap_to_sweep(meshes, centre, n, radius, height, tolerance=0.45):
    """Bound minimum Euclidean distance to a finite swept cylinder over all mesh triangles."""
    best = float("inf")
    for p in meshes:
        triangles = p.triangles
        while len(triangles):
            c = triangles.mean(axis=1)
            d = c - centre
            ax = d @ n
            rad = np.linalg.norm(d - ax[:, None] * n, axis=1)
            dist = np.hypot(
                np.maximum(0, abs(ax) - height), np.maximum(0, rad - radius)
            )
            best = min(best, float(dist.min()))
            bound = np.linalg.norm(triangles - c[:, None, :], axis=2).max(axis=1)
            t = triangles[dist - bound < best - tolerance]
            if not len(t):
                break
            a, b, c = t.transpose(1, 0, 2)
            ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
            triangles = np.concatenate(
                [
                    np.stack(block, axis=1)
                    for block in ((a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca))
                ]
            )
    return best - tolerance


def write_csv(path, head, rows):
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)


def generate(out):
    config = json.loads((HERE / "geometry.json").read_text())
    g = config["guard_tube_center_mm"]
    pcb_z = config["board_bottom_z_mm"]
    out.mkdir(parents=True, exist_ok=True)
    stls = out / "stl"
    stls.mkdir(exist_ok=True)
    scene = trimesh.Scene()
    parts, stock, static, prop_data, installation, rods = {}, {}, [], {}, [], []
    # P1S 0.4/0.6 Studio machine profiles, centered parts and 5 mm brim.
    bed = footprint_box(0, 0, 256, 256)
    cutter = Polygon([(0, 0), (18, 0), (18, 28), (0, 28)])
    fit_distances = []

    def show(name, solid, group, check=True):
        drawable = mesh(solid)
        drawable.visual.face_colors = COLORS[group]
        scene.add_geometry(drawable, node_name=name)
        if check:
            static.append(
                (name, solid, drawable, np.asarray(solid.bounding_box()).reshape(2, 3))
            )
        return drawable

    def part(name, world, local=None, group="print"):
        num = parts.get(name, [0])[0] + 1
        show(name + f"_{num}", world, group, check=not name.startswith("propeller_"))
        if name in parts:
            parts[name][0] = num
            return
        p = mesh((world if local is None else local).simplify(0.002))
        p.apply_translation(
            [-p.bounds.mean(axis=0)[0], -p.bounds.mean(axis=0)[1], -p.bounds[0, 2]]
        )
        path = stls / (name + ".stl")
        p.export(path)
        p = trimesh.load_mesh(path)
        assert p.is_volume and p.is_watertight and p.body_count == 1, (
            name,
            p.is_volume,
            p.body_count,
        )
        footprint = MultiPoint(p.vertices[:, :2] + [128, 128]).convex_hull.buffer(5)
        assert (
            bed.contains(footprint)
            and not cutter.intersects(footprint)
            and p.extents[2] < 250
        ), name
        fit_distances.append(
            [name, footprint.distance(bed.boundary), footprint.distance(cutter)]
        )
        parts[name] = [num, p.volume / 1000, *p.extents]

    def tube(name, a, b, od, inner, square=False, split=False):
        v = unit(b - a)
        if split:
            mid = (a + b) / 2
            sleeve = bar(mid - 18 * v, mid + 18 * v, 8.5) - bar(
                mid - 19 * v, mid + 19 * v, od + 0.4
            )
            part(
                "guard_slip_sleeve",
                sleeve,
                sleeve.transform(np.column_stack((basis(v).T, -basis(v).T @ mid))),
            )
            tube(name + "_half", a, mid, od, inner, square)
            tube(name + "_half", mid, b, od, inner, square)
            return
        a, b = a + 0.35 * v, b - 0.35 * v
        shape = bar(a, b, od, square) - bar(a - v, b + v, inner, square)
        num = len(stock.setdefault(name, [])) + 1
        stock[name].append((np.linalg.norm(b - a), od, inner, square))
        show(f"{name}_{num}", shape, "carbon" if square else "guard")
        rods.append((a, b, square))

    # Flat open octagonal carrier with four frame-only board supports and battery strap slots.
    hub = polygon_plate(109, DECK_T) - polygon_plate(77, DECK_T + 4)
    for s in (-1, 1):
        hub += box([19, 177, DECK_T], [s * 42, 0, 0])
        hub += box([169, 13, DECK_T], [0, s * 54, 0])
    for ang in range(0, 360, 45):
        for x, y, diam in ((90, 11, 3.4), (90, -11, 3.4), (97, 0, 3.4)):
            hub -= vertical_hole(x, y, diam).rotate([0, 0, ang])
    for s, t in product((-1, 1), repeat=2):
        hub -= vertical_hole(s * 54, t * 54, 3.4)
        hub -= box([13, 3.4, 12], [s * 42, t * 29, 0])
    for k in (45, 135, 225, 315):
        v = np.array([cos(k * pi / 180), sin(k * pi / 180), 0])
        end = 114 * v
        sleeve = bar(106 * v, 133 * v, 8.7) - bar(end, 134 * v, 5.4)
        link = box([21, 8, DECK_T], [107, 0, 0]).rotate([0, 0, k])
        hub += (sleeve + link) - bar(end, 134 * v, 5.4)
    for ang in (45, 135, 225, 315):
        hub -= vertical_hole(97, 0, 3.4).rotate([0, 0, ang])
    part("carrier", hub)
    board = box([144, 144, 1.6], [0, 0, pcb_z + 0.8])
    for x, y in product((-54, 54), repeat=2):
        p = np.array([x, y, 0])
        board -= vertical_hole(x, y, 3.2)
        show(f"post_{x}_{y}", bar(p + DECK_T / 2 * Z, p + pcb_z * Z, 6), "metal")
    show("PCB", board, "board")
    # Two insulating screw stacks carry a removable antenna support on the PCB mounting holes.
    mast_z = pcb_z + 1.6 + 14
    mast_foot = np.array([0.0, -88.0, mast_z])
    fork = []
    for x in (-54.0, 54.0):
        start = np.array([x, -54.0, mast_z])
        show(f"antenna_post_{x}", bar(start - 14 * Z, start, 6), "metal")
        fork.append(
            m.Manifold.batch_hull(
                [bar(start, start + 3 * Z, 9), bar(mast_foot, mast_foot + 3 * Z, 9)]
            )
        )
    fork.append(box([14, 2.4, 86], [0, -89, mast_z + 43]))
    support = join(fork)
    for x in (-54.0, 54.0):
        q = np.array([x, -54.0, mast_z])
        support -= bar(q - Z, q + 4 * Z, 3.4)
    part("antenna_support", support, support.rotate([90, 0, 0]))
    show("Molex_FPC_antenna", box([10, 0.1, 79], [0, -90.25, mast_z + 43]), "board")
    for x, y in product((-5.8, 5.8), (-36, -16, 16, 36)):
        p = np.array([x, y, pcb_z])
        show(f"can_{x}_{y}", bar(p - 12.5 * Z, p, 10), "metal")
    show("pack", box([138, 47, 36], [0, 0, -21.3]), "pack")
    # Reserved terminal area including lead-bend allowance. This is replaceable by production vendor CAD.
    height = 13.0
    top_keepout = join(
        [bar([x, -54, pcb_z], [x, -54, pcb_z + 30], 8) for x in (-54, 54)]
    )
    show(
        "top_equipment_envelope",
        box([105, 97, height], [0, -20.5, pcb_z + 1.6 + height / 2]) - top_keepout,
        "board",
    )
    show("north_lug_envelope", box([104, 43, 34], [0, 49.5, pcb_z + 1.6 + 17]), "metal")
    show(
        "north_lead_envelope", box([72, 35, 15], [0, 89.5, pcb_z + 1.6 + 7.5]), "metal"
    )
    show(
        "south_regulator_envelope",
        box([12.20, 9.09, 10.4], [-60.015, -63.25, pcb_z + 1.6 + 5.2]),
        "board",
    )
    show("bottom_bus_envelope", box([98, 22, 19], [0, 0, pcb_z - 9.5]), "metal")
    # Eight keyed booms. Positive motor axes point from mounting face to propeller.
    rotors = []
    props = {h: propeller(h) for h in ("CW", "CCW")}
    prop_data = screening(props["CW"])
    prop_data["unmeasured_polar_sensitivity"] = {
        name: [static_aero(speed, slope, drag) for speed in (6000, 8000, 10000)]
        for name, slope, drag in [
            ("slope_3p5_Cd0p055", 3.5, 0.055),
            ("slope_5p5_Cd0p025", 5.5, 0.025),
        ]
    }
    assert abs(props["CW"].volume() - props["CCW"].volume()) < 0.001
    for row, angle in zip(
        config["rotors"], (45, 90, 180, 135, 225, 270, 0, 315), strict=True
    ):
        i = row["motor"]
        h = row["positive_spin"]
        t = (i - 1) % 4 + 1
        p = np.array(row["center_mm"], dtype=float)
        n = np.array(row["axis_flu"])
        s = np.sign(p[2])
        az = angle * pi / 180
        radial = unit(p - p[2] * Z)
        radial = unit(radial - n * (radial @ n))
        face = p - config["motor_face_to_prop_midplane_mm"] * n
        yaw = basis(Z, np.array([cos(az), sin(az), 0]))
        root = (108 if angle % 90 else 97) * yaw[:, 0] + s * 19 * Z
        tip = face - 27 * radial - 10 * n
        d = unit(tip - root)
        local_foot = arm_root(yaw.T @ root, yaw.T @ d, s)
        foot_world = local_foot.rotate([0, 0, angle])
        part(
            f"arm_root_{t}", foot_world, local_foot.rotate([180 if s < 0 else 0, 0, 0])
        )
        pod = motor_pod(face, n, tip, d, radial)
        pod_rotation = basis(-n, radial).T
        part(
            f"motor_pod_{t}",
            pod,
            pod.transform(np.column_stack((pod_rotation, -pod_rotation @ face))),
        )
        tube(f"motor_boom_{t}", root, tip, ARM_OD, ARM_ID, True)
        show(f"motor_{i}", bar(face, face + 32 * n, 27.7), "motor")
        hhalf = HUB_THICK / 2
        metal = bar(p - (hhalf + 6) * n, p - hhalf * n, 26) + bar(
            p - hhalf * n, p + (hhalf - 0.3) * n, 7.98
        )
        cap = bar(p + hhalf * n, p + (hhalf + 3) * n, 26) - bar(
            p + (hhalf - 1) * n, p + (hhalf + 4) * n, 8.5
        )
        for sign in (-1, 1):
            hole = p + sign * 9 * np.cross(n, radial)
            metal -= bar(hole - (hhalf + 7) * n, hole - (hhalf - 0.1) * n, 2.5)
            metal -= bar(hole - (hhalf + 1.2) * n, hole - (hhalf - 0.5) * n, 4.15)
            cap -= bar(hole + (hhalf - 1) * n, hole + (hhalf + 4) * n, 4.25)
            # Shanks and screw heads are rotating hardware. Screw tips in the
            # custom threaded region await the measured bell-side interface.
            q = hole + (hhalf + 3) * n
            fastener = bar(q - 10 * n, q, 4) + bar(q, q + 3 * n, 7)
            show(f"shoulder_{i}_{sign}", fastener, "metal")
        show(f"back_flange_{i}", metal, "metal")
        show(f"cap_{i}", cap, "metal")
        shape = props[h]
        actual_prop = shape.transform(np.column_stack((basis(n, radial), p)))
        for component in (cap, metal):
            assert (component ^ actual_prop).volume() < 0.005, (
                f"Propeller-to-metal interference on M{i}"
            )
        part(
            f"propeller_{h}",
            shape.transform(np.column_stack((basis(n, radial), p))),
            shape.rotate([0, 0, 45]),
            h,
        )
        rotors.append((p, n))
        installation.append([i, t, "top" if s > 0 else "bottom", angle, h, *p, *n])
    # Eight 3-way corner nodes, four mid-post tees, four stays and twelve frame edges.
    mids = [
        g * np.array(v, dtype=float)
        for v in ((1, 1, 0), (-1, 1, 0), (-1, -1, 0), (1, -1, 0))
    ]
    for k, c in enumerate(mids):
        nxt = mids[(k + 1) % 4]
        fwd = unit(nxt - c)
        back = unit(mids[k - 1] - c)
        towards = -unit(c)
        part("guard_tee", guard_node(c, [Z, -Z, towards]))
        tube(
            "guard_stay",
            -114 * towards,
            c + 5.8 * towards,
            GUARD_OD,
            GUARD_ID,
            split=True,
        )
        for s in (-1, 1):
            corner = c + s * g * Z
            part("guard_corner", guard_node(corner, [fwd, back, -s * Z]))
            tube(
                "edge_x" if k % 2 == 0 else "edge_y",
                corner + 5.8 * fwd,
                nxt + s * g * Z - 5.8 * fwd,
                GUARD_OD,
                GUARD_ID,
                split=k % 2 == 0,
            )
            tube(
                "guard_vertical",
                c + s * 5.8 * Z,
                corner - s * 5.8 * Z,
                GUARD_OD,
                GUARD_ID,
            )
    fit_articles(out)
    interface_view(out)
    audit(
        out,
        config,
        scene,
        static,
        rotors,
        prop_data,
        parts,
        stock,
        fit_distances,
        installation,
        rods,
    )


def audit(out, cfg, scene, static, rotors, prop_data, parts, stock, fit, install, rods):
    g = cfg["guard_tube_center_mm"]
    overlaps = []
    for (a, sa, _, ba), (b, sb, _, bb) in combinations(static, 2):
        if not np.all(np.minimum(ba[1], bb[1]) - np.maximum(ba[0], bb[0]) > 1e-5):
            continue
        vol = (sa ^ sb).volume()
        if vol > 0.1:
            overlaps.append(
                (a, b, round(vol, 1), np.round((sa ^ sb).bounding_box(), 1).tolist())
            )
    assert not overlaps, overlaps
    # Use the exact mesh radial and axial extremes rounded outwards to a single swept cylinder.
    r = np.ceil(prop_data["diameter_mm"] / 2 * 10) / 10
    # Include the clamp screw heads as well as the pitched polymer.
    h = np.ceil(max(prop_data["axial_half_envelope_mm"], HUB_THICK / 2 + 6) * 10) / 10
    zones = prop_data["swept_zones_radius_half_height_mm"]
    net_gap = min(
        np.min(g - np.abs(p) - rad * np.sqrt(1 - n * n) - half * abs(n))
        for p, n in rotors
        for rad, half in zones
    )
    rod_gap = float("inf")
    core_gap = float("inf")
    fixed_gap = float("inf")
    motor_bell_gap = float("inf")
    for i, (p, n) in enumerate(rotors, 1):
        excluded = {f"back_flange_{i}", f"cap_{i}", f"motor_{i}"}
        groups = [[], [], []]
        for name, _, obj, _ in static:
            if name not in excluded and not name.startswith(f"shoulder_{i}_"):
                groups[0].append(obj)
            if name.startswith(
                (
                    "PCB",
                    "can_",
                    "pack",
                    "post_",
                    "bottom_bus",
                    "north_lug",
                    "north_lead",
                    "top_equipment",
                    "south_regulator",
                    "antenna_",
                    "Molex_",
                )
            ):
                groups[1].append(obj)
            if name.startswith(("motor_boom", "guard_", "edge_")):
                groups[2].append(obj)
        for rad, half in zones:
            fixed_gap = min(fixed_gap, gap_to_sweep(groups[0], p, n, rad, half))
            core_gap = min(core_gap, gap_to_sweep(groups[1], p, n, rad, half))
            rod_gap = min(rod_gap, gap_to_sweep(groups[2], p, n, rad, half))
        motor_bell_gap = min(
            motor_bell_gap,
            cfg["motor_face_to_prop_midplane_mm"]
            - 32
            - prop_data["axial_half_envelope_mm"],
        )

    def support(axis, d):
        return max(
            rad * np.linalg.norm(np.cross(axis, d)) + half * abs(axis @ d)
            for rad, half in zones
        )

    pairs = []
    for (p, n), (q, v) in combinations(rotors, 2):
        delta = p - q
        pairs.append(
            max(
                abs(delta @ d) - support(n, d) - support(v, d)
                for d in (unit(delta), n, v)
            )
        )
    assert min(fixed_gap, net_gap, min(pairs), motor_bell_gap) > 0, (
        fixed_gap,
        net_gap,
        min(pairs),
        motor_bell_gap,
    )
    # Six removable knotted/hemmed panels. Taut nominal planes are the clearance references.
    for axis in range(3):
        w, v = [i for i in range(3) if i != axis]
        for s in (-1, 1):
            strips = []
            for along, across in [(w, v), (v, w)]:
                for x in np.arange(-g + 5, g, 12):
                    ext = np.ones(3) * 0.5
                    ext[along] = 2 * g
                    centre = np.zeros(3)
                    centre[axis] = s * g
                    centre[across] = x
                    piece = trimesh.creation.box(extents=ext)
                    piece.apply_translation(centre)
                    strips.append(piece)
            panel = trimesh.util.concatenate(strips)
            panel.visual.face_colors = [126, 143, 129, 55]
            scene.add_geometry(panel, node_name=f"net_{axis}_{s}")
    scene.apply_scale(0.001)
    scene.export(out / "assembly.glb")
    viewed = trimesh.load_scene(out / "assembly.glb")
    extents = np.round(viewed.extents * 1000, 2).tolist()
    write_csv(
        out / "print_list.csv",
        ["part", "quantity", "each_cm3", "length_mm", "width_mm", "height_mm"],
        [[name, v[0], *[round(x, 2) for x in v[1:]]] for name, v in parts.items()],
    )
    write_csv(
        out / "rotor_installation.csv",
        [
            "M",
            "root_and_pod_type",
            "hub_face",
            "root_clock_deg",
            "positive_spin_from_axis_tip",
            "x_mm",
            "y_mm",
            "z_mm",
            "axis_x",
            "axis_y",
            "axis_z",
        ],
        install,
    )
    tubes = []
    tube_mass = 0
    for key, items in stock.items():
        lengths, od, inner, square = zip(*items)
        assert np.ptp(lengths) < 0.01
        tubes.append(
            [
                key,
                len(lengths),
                "square" if square[0] else "round",
                od[0],
                inner[0],
                round(lengths[0], 2),
            ]
        )
        tube_mass += (
            sum(lengths)
            * (od[0] ** 2 - inner[0] ** 2)
            * (1 if square[0] else pi / 4)
            * 1.6
            / 1000
        )
    write_csv(
        out / "tube_cuts.csv",
        ["part", "count", "section", "outside_mm", "inside_mm", "cut_length_mm"],
        tubes,
    )
    result = {
        "geometry_units": "mm",
        "external_dimensions_mm": extents,
        "guard_plane_coordinate_mm": g,
        "mesh_parts_checked": len(parts),
        "printed_piece_count_with_rotors": sum(v[0] for v in parts.values()),
        "outer_bounding_cylinder_radius_and_half_height_mm": [r, h],
        "net_nominal_clearance_mm": round(net_gap, 2),
        "other_swept_rotor_clearance_mm": round(min(pairs), 2),
        "stationary_geometry_clearance_mm": round(fixed_gap, 2),
        "board_equipment_pack_and_posts_clearance_mm": round(core_gap, 2),
        "arm_and_cage_clearance_mm": round(rod_gap, 2),
        "own_bell_face_conservative_separation_mm": round(motor_bell_gap, 2),
        "nominal_solid_collisions": overlaps,
        "min_P1S_profile_bed_margin_with_5mm_brim_mm": round(min(a[1] for a in fit), 2),
        "min_P1S_cutter_margin_with_5mm_brim_mm": round(min(a[2] for a in fit), 2),
        "frame_prints_mass_g_at_1p10_g_cm3": round(
            sum(
                v[0] * v[1] * 1.10
                for k, v in parts.items()
                if not k.startswith("propeller_")
            ),
            1,
        ),
        "carbon_stock_mass_g_at_1p60_g_cm3": round(tube_mass, 1),
        "propeller": prop_data,
    }
    (out / "checks.json").write_text(json.dumps(result, indent=2) + "\n")
    draw_view(out, scene, rods, rotors, g)
    print(json.dumps(result, indent=2))


def draw_view(out, scene, rods, rotors, g):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(11, 5.3), layout="constrained")
    axes = [
        fig.add_subplot(121, projection="3d"),
        fig.add_subplot(122, projection="3d"),
    ]
    fig.suptitle(
        "Standalone V2  ·  250 mm reversible printed rotor", fontsize=15, weight="bold"
    )
    colors = {"CW": "#BC683C", "CCW": "#4488A2"}
    for ax in axes:
        for a, b, square in rods:
            ax.plot(
                *np.stack((a, b)).T,
                color="#354B55" if square else "#749383",
                lw=2.8 if square else 1,
            )
        for node in scene.graph.nodes_geometry:
            if not node.startswith(
                (
                    "propeller_",
                    "PCB",
                    "carrier_",
                    "pack",
                    "top_equipment",
                    "north_lug",
                    "motor_pod_",
                )
            ):
                continue
            mat, key = scene.graph[node]
            p = scene.geometry[key].copy()
            p.apply_transform(mat)
            color = next(
                (
                    v
                    for k, v in colors.items()
                    if node.startswith("propeller_" + k + "_")
                ),
                "#697E78",
            )
            tri = p.triangles * 1000
            poly = Poly3DCollection(tri, facecolor=color, edgecolor="none", alpha=0.94)
            ax.add_collection3d(poly)
        for i, (p, n) in enumerate(rotors, 1):
            if ax is axes[1]:
                ax.text(*(p + 30 * n), f"M{i}", fontsize=8)
        ax.set(xlim=(-g - 13, g + 13), ylim=(-g - 13, g + 13), zlim=(-g - 13, g + 13))
        ax.set_box_aspect([1, 1, 1])
        ax.set_axis_off()
    axes[0].view_init(23, -60)
    axes[1].view_init(87, -86)
    axes[0].set_title("Onboard tubular guard and two blade hands")
    axes[1].set_title("Board, battery-lug space and indexed corner booms")
    fig.savefig(out / "layout.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=HERE / "results")
    generate(parser.parse_args().output)
