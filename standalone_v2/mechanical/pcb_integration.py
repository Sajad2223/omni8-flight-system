"""Integrate the actual Standalone V2 KiCad board at its mechanical mounting datum."""

import argparse
import json
import struct
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
# KiCad GLB: x right, y up, z toward viewer. Body: x forward, y left, z up.
PCB_TO_BODY = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0.024], [0, 0, 0, 1]])
RESERVOIR_REFS = {f"C{i}11" for i in range(1, 9)}


def read_glb(path):
    """Read KiCad's indexed triangle GLB without instantiating thousands of STEP faces."""
    with path.open("rb") as stream:
        magic, version, _, header_bytes, tag = struct.unpack("<4s4I", stream.read(20))
        if magic != b"glTF" or version != 2 or tag != 0x4E4F534A:
            raise ValueError(f"Expected glTF 2.0 with JSON chunk in {path}")
        data = json.loads(stream.read(header_bytes))
        size, tag = struct.unpack("<2I", stream.read(8))
        if tag != 0x004E4942:
            raise ValueError("Missing binary glTF geometry")
        return data, stream.read(size)


def accessor(data, binary, index):
    a = data["accessors"][index]
    view = data["bufferViews"][a["bufferView"]]
    dtype = np.dtype({5123: "<u2", 5125: "<u4", 5126: "<f4"}[a["componentType"]])
    width = {"SCALAR": 1, "VEC3": 3}[a["type"]]
    offset = view.get("byteOffset", 0) + a.get("byteOffset", 0)
    return np.ndarray(
        (a["count"], width),
        dtype=dtype,
        buffer=binary,
        offset=offset,
        strides=(view.get("byteStride", width * dtype.itemsize), dtype.itemsize),
    )


def compact_mesh(data, binary, mesh_id):
    """Combine coloured face patches into a local mesh for sharing across identical parts."""
    points, triangles, colors = [], [], []
    count = 0
    for primitive in data["meshes"][mesh_id]["primitives"]:
        if primitive.get("mode", 4) != 4:
            raise ValueError("Expected triangle primitives in the KiCad export")
        pts = accessor(data, binary, primitive["attributes"]["POSITION"])
        indices = accessor(data, binary, primitive["indices"]).reshape(-1, 3)
        material = data["materials"][primitive["material"]]
        rgba = material["pbrMetallicRoughness"].get("baseColorFactor", [1, 1, 1, 1])
        points.append(pts)
        colors.append(
            np.tile(np.rint(np.array(rgba) * 255).astype(np.uint8), (len(pts), 1))
        )
        triangles.append(indices.astype(np.int64) + count)
        count += len(pts)
    # Keep the material boundary when indexing adjacent faces. Geometry quantization
    # of one micrometre is much smaller than the mechanical tolerances under study.
    pts = np.concatenate(points)
    rgba = np.concatenate(colors)
    keys = np.column_stack([np.rint(pts * 1e6).astype(np.int32), rgba])
    _, keep, indices = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    return trimesh.Trimesh(
        vertices=pts[keep],
        faces=indices[np.concatenate(triangles)],
        vertex_colors=rgba[keep],
        process=False,
    )


def add_board(scene, board_file, board_z):
    data, binary = read_glb(board_file)
    geometries, boxes, skipped = {}, {}, set()

    def visit(node_id, transform, ref):
        node = data["nodes"][node_id]
        name = node.get("name", "")
        if name and not name.startswith("=>"):
            ref = name
        if ref in RESERVOIR_REFS:
            skipped.add(
                ref
            )  # Mechanical scene supplies a model of the nominated Ø10 x 12.5 can.
            return
        local = np.eye(4)
        if "matrix" in node:
            local = np.array(node["matrix"]).reshape(4, 4).T
        else:
            local[:3, :3] = Rotation.from_quat(
                node.get("rotation", [0, 0, 0, 1])
            ).as_matrix()
            local[:3, :3] *= node.get("scale", [1, 1, 1])
            local[:3, 3] = node.get("translation", [0, 0, 0])
        transform = transform @ local
        if "mesh" in node:
            mesh_id = node["mesh"]
            definition = data["meshes"][mesh_id]
            # KiCad references the same binary accessors across repeated ESC channels.
            key = tuple(
                (p["attributes"]["POSITION"], p["indices"], p["material"])
                for p in definition["primitives"]
            )
            if key not in geometries:
                gname = f"KiCad {len(geometries):03d} {definition.get('name', '')}"
                mesh = compact_mesh(data, binary, mesh_id)
                geometries[key] = (gname, mesh)
                scene.geometry[gname] = mesh
            gname, mesh = geometries[key]
            tag = ref or definition.get("name", "PCB")
            scene.graph.update(
                frame_to=f"Populated PCB {tag} {node_id}",
                matrix=transform,
                geometry=gname,
            )
            bounds = trimesh.transform_points(
                trimesh.bounds.corners(mesh.bounds), transform
            )
            boxes.setdefault(tag, []).extend([bounds.min(axis=0), bounds.max(axis=0)])
        for child in node.get("children", []):
            visit(child, transform, ref)

    for root in data["scenes"][data.get("scene", 0)]["nodes"]:
        transform = PCB_TO_BODY.copy()
        transform[2, 3] = board_z / 1000
        visit(root, transform, "")
    if skipped != RESERVOIR_REFS:
        raise ValueError(
            f"Reservoir references do not match the mechanical envelopes ({skipped})"
        )
    return {
        tag: np.array([np.min(points, axis=0), np.max(points, axis=0)]) * 1000
        for tag, points in boxes.items()
    }


def draw_assembly(scene, output):
    """Plot the populated board from above and its stack from the side in body axes."""
    from PIL import Image, ImageDraw
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def project(selected, right, up, crop, pixel_width=1080):
        # Orthographic top/side sections with painter ordering and face shading.
        right, up = np.asarray(right), np.asarray(up)
        depth = np.cross(right, up)
        basis = np.array([right, up, depth]).T
        ysize = round(pixel_width * (crop[3] - crop[2]) / (crop[1] - crop[0]))
        canvas = Image.new("RGB", (pixel_width, ysize), "#f9faf8")
        painter = ImageDraw.Draw(canvas)
        polys, distances, fills = [], [], []
        for node in scene.graph.nodes_geometry:
            if not selected(node):
                continue
            transform, geometry = scene.graph.get(node)
            mesh = scene.geometry[geometry]
            pts = trimesh.transform_points(mesh.vertices, transform) * 1000 @ basis
            tris = pts[mesh.faces]
            raw_normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
            visible = raw_normal[:, 2] > 1e-10
            if not np.any(visible):
                continue
            tri = tris[visible]
            normal = raw_normal[visible]
            normal /= np.linalg.norm(normal, axis=1)[:, None]
            rgb = mesh.visual.face_colors[visible, :3] / 255.0
            if node.startswith("Populated PCB"):
                rgb = np.where(
                    rgb <= 0.0031308, 12.92 * rgb, 1.055 * rgb ** (1 / 2.4) - 0.055
                )
            shade = 0.60 + 0.40 * np.clip(
                normal @ np.array([-0.32, 0.43, 0.84]), 0.0, 1.0
            )
            fills.append(np.clip(255 * rgb * shade[:, None], 0, 255).astype(np.uint8))
            distances.append(tri[:, :, 2].mean(axis=1))
            xy = tri[:, :, :2].copy()
            xy[:, :, 0] = (xy[:, :, 0] - crop[0]) * pixel_width / (crop[1] - crop[0])
            xy[:, :, 1] = (crop[3] - xy[:, :, 1]) * ysize / (crop[3] - crop[2])
            polys.append(xy.astype(np.int32).reshape(-1, 6))
        pts = np.concatenate(polys)
        rgb = np.concatenate(fills)
        for i in np.argsort(np.concatenate(distances), kind="stable"):
            painter.polygon(tuple(pts[i].tolist()), fill=tuple(rgb[i].tolist()))
        return canvas

    def populated(node):
        return node.startswith(("Populated PCB", "Footprint envelope"))

    def equipment(node):
        return populated(node) or node.startswith(
            (
                "Molex",
                "antenna_support",
                "antenna_post",
                "can_",
                "post_",
                "carrier_",
                "pack",
                "Factory power",
                "north_lug",
                "north_lead",
                "bottom_bus",
            )
        )

    fig, (top, side) = plt.subplots(
        1, 2, figsize=(12, 5.9), gridspec_kw={"width_ratios": [1, 1.2]}
    )
    for ax in (top, side):
        ax.set_axis_off()
    top.imshow(
        project(populated, [1, 0, 0], [0, 1, 0], [-73, 73, -73, 73]),
        extent=(-73, 73, -73, 73),
    )
    for x, y, label in [
        (76, 39, "M2"),
        (76, 13, "M1"),
        (76, -13, "M8"),
        (76, -39, "M7"),
        (-76, 39, "M3"),
        (-76, 13, "M4"),
        (-76, -13, "M5"),
        (-76, -39, "M6"),
    ]:
        top.text(
            x,
            y,
            label,
            fontsize=8.2,
            ha="center",
            va="center",
            weight="bold",
            color="#364b50",
        )
    top.set(xlim=(-83, 83), ylim=(-92, 82), title="Populated board  ·  +X right, +Y up")
    for sx, sy, tx, ty, label in [
        (-34, -67, -43, -81, "SWD"),
        (-16, -62, -18, -86, "STM32"),
        (-4, -61, 2, -81, "IMU"),
        (34, -61, 38, -86, "LoRa"),
        (46, -68, 62, -81, "U.FL"),
    ]:
        top.annotate(
            label,
            (sx, sy),
            (tx, ty),
            fontsize=8,
            ha="center",
            arrowprops=dict(arrowstyle="-", lw=0.75, color="#697d81"),
        )
    crop = (-114, 114, -42, 129)
    side.imshow(project(equipment, [1, 0, 0], [0, 0, 1], crop), extent=crop)
    side.set(
        xlim=(-122, 205),
        ylim=(-48, 130),
        title="Central assembly  ·  viewed from the south",
    )
    for label, x, y, ly in [
        ("Flex antenna on PCB posts", 5, 98, 97),
        ("Fuse, shunt and G10 plates", 42, 50, 62),
        ("PCB and soldered modules", 68, 25, 39),
        ("Underside capacitors", 10, 14, 18),
        ("Structural carrier", 109, 0, -3),
        ("4S pack allowance", 69, -22, -26),
    ]:
        side.annotate(
            label,
            (x, y),
            (115, ly),
            ha="left",
            va="center",
            fontsize=8.0,
            arrowprops=dict(arrowstyle="-", lw=0.75, color="#697d81"),
        )
    fig.suptitle(
        "Standalone V2  ·  one-board controller and power assembly",
        fontsize=16,
        weight="bold",
    )
    fig.text(
        0.5,
        0.04,
        "144 × 144 mm PCB on 108 mm mounting pitch  ·  KiCad library solids plus fitted-component and harness allowances",
        ha="center",
        fontsize=9,
        color="#40555b",
    )
    fig.subplots_adjust(left=0.025, right=0.985, top=0.85, bottom=0.14, wspace=0.02)
    fig.savefig(output, dpi=170, facecolor="white", bbox_inches="tight")
    plt.close(fig)


def add_power_stack(scene, top_z, manufacturing):
    """Place the supplier's actual DXF profiles and the documented fuse/shunt envelopes."""
    import manifold3d as manifold
    from propeller import mesh

    def sheet(path, thickness):
        data = path.read_text().splitlines()
        entities = []
        item = {}
        for code, value in zip(data[::2], data[1::2], strict=True):
            if code == "0":
                if item:
                    entities.append(item)
                item = {"entity": value}
            else:
                item[code] = value
        points = [
            [float(e["10"]), float(e["20"])] for e in entities if e["entity"] == "LINE"
        ]
        assert len(points) == 4, path
        solid = manifold.CrossSection([points]).extrude(thickness)
        for e in entities:
            if e["entity"] == "CIRCLE":
                solid -= manifold.Manifold.cylinder(
                    thickness + 2, float(e["40"]), circular_segments=40
                ).translate([float(e["10"]), float(e["20"]), -1])
        assert solid.volume() > 0, path
        return solid

    def display(name, solid, color):
        part = mesh(solid)
        part.apply_scale(0.001)
        part.visual.face_colors = color
        scene.add_geometry(part, node_name="Factory power " + name)

    fr4 = [122, 135, 105, 255]
    copper = [191, 119, 68, 255]
    metal = [133, 150, 155, 255]
    for name, z in [("carrier_lower_g10", 8), ("carrier_upper_g10", 20)]:
        display(
            name,
            sheet(manufacturing / (name + ".dxf"), 2).translate([0, 0, top_z + z]),
            fr4,
        )
    rail = sheet(manufacturing / "busbar_C110.dxf", 3)
    for name, y in (("positive rail", 52), ("return rail", 66)):
        display(name, rail.translate([0, y, top_z + 10]), copper)
    for x, y in ((-45, 56), (45, 56), (-49, 68), (49, 68), (0, 30)):
        for start, length in [(0, 8), (10, 10)]:
            display(
                f"G10 post {x} {y} {start}",
                manifold.Manifold.cylinder(length, 2.8, circular_segments=24).translate(
                    [x, y, top_z + start]
                ),
                metal,
            )
    for name, y, width, depth, height, pitch in [
        ("fuse envelope", 36, 41, 12, 8, 15),
        ("shunt envelope", 59, 85, 18, 3, 30),
    ]:
        block = manifold.Manifold.cube([width, depth, height], center=True).translate(
            [0, y, top_z + 22 + height / 2]
        )
        display(name, block, metal if y == 59 else [93, 109, 121, 255])
        for x in (-pitch, pitch):
            display(
                f"terminal {x} {y}",
                manifold.Manifold.cylinder(
                    12 - height, 4.6, circular_segments=6
                ).translate([x, y, top_z + 22 + height]),
                copper,
            )


def main():
    import csv
    from frame import gap_to_sweep

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcb_glb", type=Path)
    parser.add_argument("--results", type=Path, default=HERE / "results")
    args = parser.parse_args()
    result_path = args.results / "checks.json"
    report = json.loads(result_path.read_text())
    cfg = json.loads((HERE / "geometry.json").read_text())
    board_z = cfg["board_bottom_z_mm"]
    scene = trimesh.load_scene(args.results / "assembly.glb", process=False)
    # Drop broad collision-check proxies. Preserve the real-size capacitors,
    # documented bus/flanged terminal space and envelopes for missing 3D models.
    for name in list(scene.graph.nodes_geometry):
        if name in {
            "PCB",
            "top_equipment_envelope",
            "south_regulator_envelope",
            "bottom_bus_envelope",
            "north_lug_envelope",
        }:
            scene.delete_geometry(scene.graph[name][1])
    add_power_stack(
        scene,
        board_z + cfg["board_size_mm"][2],
        HERE.parent / "electronics" / "production",
    )
    bounds = add_board(scene, args.pcb_glb, board_z)
    pcb = bounds["Omni8Standalone_PCB"]
    assert np.allclose(pcb[0], [-72, -72, board_z], atol=0.15) and np.allclose(
        pcb[1], [72, 72, board_z + 1.6], atol=0.15
    ), pcb
    coords = []
    with (
        HERE.parent / "electronics" / "production" / "component_envelopes.csv"
    ).open() as f:
        for row in csv.DictReader(f):
            x0, x1, y0, y1, h = (float(row[k]) for k in list(row.keys())[2:7])
            aabb = np.array([[x0, y0, board_z + 1.6], [x1, y1, board_z + 1.6 + h]])
            coords.append((row["Reference"], row["Value"], aabb))
            if row["Reference"] not in bounds:
                body = trimesh.creation.box(extents=(aabb[1] - aabb[0]) / 1000)
                body.apply_translation(aabb.mean(axis=0) / 1000)
                body.visual.face_colors = [54, 87, 96, 255]
                scene.add_geometry(
                    body,
                    node_name="Footprint envelope "
                    + row["Reference"]
                    + " "
                    + row["Value"],
                )
    all_bounds = list(bounds.items()) + [
        (ref + " courtyard", aabb) for ref, _, aabb in coords
    ]
    distances = []
    zones = report["propeller"]["swept_zones_radius_half_height_mm"]
    for row in cfg["rotors"]:
        p = np.array(row["center_mm"])
        n = np.array(row["axis_flu"])
        for rad, height in zones:
            # Distance to the finite cylinder is 1-Lipschitz; an entire AABB
            # cannot approach closer than centre-distance less its half diagonal.
            for key, b in all_bounds:
                d = b.mean(axis=0) - p
                ax = d @ n
                r = np.linalg.norm(d - ax * n)
                lower = (
                    np.hypot(max(0, r - rad), max(0, abs(ax) - height))
                    - np.linalg.norm(b[1] - b[0]) / 2
                )
                distances.append((lower, key, row["motor"], b, p, n, rad, height))
    best = np.inf
    nearest = None
    for lower, key, i, b, p, n, rad, height in sorted(distances, key=lambda x: x[0]):
        if lower >= best:
            break
        if np.any(b[1] - b[0] < 1e-8):
            b = np.array([b[0] - 0.001, b[1] + 0.001])
        proxy = trimesh.creation.box(extents=b[1] - b[0])
        proxy.apply_translation(b.mean(axis=0))
        gap = gap_to_sweep([proxy], p, n, rad, height)
        if gap < best:
            best, nearest = gap, (key, i)
    assert best > 0, (best, nearest)
    full = args.results / "assembly_populated.glb"
    scene.export(full)
    final = trimesh.load_scene(full, process=False)
    assert np.allclose(
        final.extents * 1000, report["external_dimensions_mm"], atol=0.01
    )
    assert len(final.graph.nodes_geometry) > 600
    # Distinct board measurements are generated separately so frame-only rebuilding
    # cannot leave old populated-board numbers in its clearance report.
    result = {
        "kicad_model_groups": len(bounds),
        "board_bounds_mm": pcb.round(3).tolist(),
        "height_qualified_by_library_or_courtyard_min_clearance_mm": round(best, 2),
        "nearest_library_or_courtyard": nearest,
        "missing_models_with_engineering_envelopes": [
            ref for ref, _, _ in coords if ref not in bounds
        ],
        "complete_scene_geometry_instances": len(final.graph.nodes_geometry),
        "external_dimensions_mm": np.round(final.extents * 1000, 2).tolist(),
    }
    (args.results / "populated_fit.json").write_text(
        json.dumps(result, indent=2) + "\n"
    )
    draw_assembly(final, args.results / "board_installation.png")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
