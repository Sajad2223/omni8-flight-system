"""Place the KiCad GLB in the cube at the PCB mounting datum and check vertical envelopes."""
import argparse
import json
import struct
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
# KiCad GLB: x right, y up, z toward viewer. Body: x forward, y left, z up.
PCB_TO_BODY = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, .0275], [0, 0, 0, 1]])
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
    return np.ndarray((a["count"], width), dtype=dtype, buffer=binary, offset=offset,
                      strides=(view.get("byteStride", width*dtype.itemsize), dtype.itemsize))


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
        colors.append(np.tile(np.rint(np.array(rgba)*255).astype(np.uint8), (len(pts), 1)))
        triangles.append(indices.astype(np.int64) + count)
        count += len(pts)
    # Keep the material boundary when indexing adjacent faces. Geometry quantization
    # of one micrometre is much smaller than the mechanical tolerances under study.
    pts = np.concatenate(points)
    rgba = np.concatenate(colors)
    keys = np.column_stack([np.rint(pts*1e6).astype(np.int32), rgba])
    _, keep, indices = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    return trimesh.Trimesh(vertices=pts[keep], faces=indices[np.concatenate(triangles)],
                           vertex_colors=rgba[keep], process=False)


def add_board(scene, board_file):
    data, binary = read_glb(board_file)
    geometries, boxes, skipped = {}, {}, set()

    def visit(node_id, transform, ref):
        node = data["nodes"][node_id]
        name = node.get("name", "")
        if name and not name.startswith("=>"):
            ref = name
        if ref in RESERVOIR_REFS:
            skipped.add(ref)  # Mechanical scene supplies a model of the nominated Ø10 x 12.5 can.
            return
        local = np.eye(4)
        if "matrix" in node:
            local = np.array(node["matrix"]).reshape(4, 4).T
        else:
            local[:3, :3] = Rotation.from_quat(node.get("rotation", [0, 0, 0, 1])).as_matrix()
            local[:3, :3] *= node.get("scale", [1, 1, 1])
            local[:3, 3] = node.get("translation", [0, 0, 0])
        transform = transform @ local
        if "mesh" in node:
            mesh_id = node["mesh"]
            definition = data["meshes"][mesh_id]
            # KiCad references the same binary accessors across repeated ESC channels.
            key = tuple((p["attributes"]["POSITION"], p["indices"], p["material"])
                        for p in definition["primitives"])
            if key not in geometries:
                gname = f"KiCad {len(geometries):03d} {definition.get('name', '')}"
                mesh = compact_mesh(data, binary, mesh_id)
                geometries[key] = (gname, mesh)
                scene.geometry[gname] = mesh
            gname, mesh = geometries[key]
            tag = ref or definition.get("name", "PCB")
            scene.graph.update(frame_to=f"Populated PCB {tag} {node_id}", matrix=transform, geometry=gname)
            bounds = trimesh.transform_points(trimesh.bounds.corners(mesh.bounds), transform)
            boxes.setdefault(tag, []).extend([bounds.min(axis=0), bounds.max(axis=0)])
        for child in node.get("children", []):
            visit(child, transform, ref)

    for root in data["scenes"][data.get("scene", 0)]["nodes"]:
        visit(root, PCB_TO_BODY, "")
    if skipped != RESERVOIR_REFS:
        raise ValueError(f"Reservoir references do not match the mechanical envelopes ({skipped})")
    return {tag: np.array([np.min(points, axis=0), np.max(points, axis=0)])*1000
            for tag, points in boxes.items()}


def draw_fit(scene, output):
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
        ysize = round(pixel_width*(crop[3]-crop[2])/(crop[1]-crop[0]))
        canvas = Image.new("RGB", (pixel_width, ysize), "#f9faf8")
        painter = ImageDraw.Draw(canvas)
        polys, distances, fills = [], [], []
        for node in scene.graph.nodes_geometry:
            if not selected(node):
                continue
            transform, geometry = scene.graph.get(node)
            mesh = scene.geometry[geometry]
            pts = trimesh.transform_points(mesh.vertices, transform)*1000 @ basis
            tris = pts[mesh.faces]
            raw_normal = np.cross(tris[:, 1]-tris[:, 0], tris[:, 2]-tris[:, 0])
            visible = raw_normal[:, 2] > 1e-10
            if not np.any(visible):
                continue
            tri = tris[visible]
            normal = raw_normal[visible]
            normal /= np.linalg.norm(normal, axis=1)[:, None]
            rgb = mesh.visual.face_colors[visible, :3] / 255.
            if node.startswith("Populated PCB"):
                rgb = np.where(rgb <= .0031308, 12.92*rgb, 1.055*rgb**(1/2.4)-.055)
            shade = .60 + .40*np.clip(normal @ np.array([-.32, .43, .84]), 0., 1.)
            fills.append(np.clip(255*rgb*shade[:, None], 0, 255).astype(np.uint8))
            distances.append(tri[:, :, 2].mean(axis=1))
            xy = tri[:, :, :2].copy()
            xy[:, :, 0] = (xy[:, :, 0]-crop[0])*pixel_width/(crop[1]-crop[0])
            xy[:, :, 1] = (crop[3]-xy[:, :, 1])*ysize/(crop[3]-crop[2])
            polys.append(xy.astype(np.int32).reshape(-1, 6))
        pts = np.concatenate(polys)
        rgb = np.concatenate(fills)
        for i in np.argsort(np.concatenate(distances), kind="stable"):
            painter.polygon(tuple(pts[i].tolist()), fill=tuple(rgb[i].tolist()))
        return canvas

    def top(node):
        return node.startswith(("Populated PCB", "Converter envelope"))

    def side(node):
        return top(node) or node.startswith(("pi_deck", "pixhawk_deck", "Reservoir capacitor",
            "Insulated post", "avionics_post_adapter", "Pi 5", "Pixhawk 4", "hub", "Battery pack allowance"))

    fig, (ax, cross) = plt.subplots(1, 2, figsize=(12.5, 6.7), gridspec_kw={"width_ratios":[1,1.22]})
    fig.patch.set_facecolor("#f9faf8")
    for panel in (ax, cross):
        panel.set_facecolor("#f9faf8")
        panel.spines[["top","right","left","bottom"]].set_visible(False)
        panel.set_xticks([]); panel.set_yticks([])
    ax.imshow(project(top, [1,0,0], [0,1,0], [-62,62,-62,62]), extent=(-62,62,-62,62))
    ax.set_xlim(-78,78); ax.set_ylim(-67,68)
    ax.set_title("PCBA viewed from above", loc="left", fontsize=14, color="#202c31", pad=10)
    for x, rows in [(65,[(2,40),(1,14),(8,-12),(7,-38)]),(-65,[(3,38),(4,12),(5,-14),(6,-40)])]:
        for m, y in rows:
            ax.text(x,y,f"M{m}",ha="left" if x>0 else "right",va="center",size=9,color="#23484f",weight="bold")
    ax.text(-59,-66,"120 × 120 mm   ·   +X right, +Y up",fontsize=9,color="#42565d")
    crop=(-118,118,-43,119)
    cross.imshow(project(side, [1,0,0], [0,0,1], crop), extent=crop)
    cross.set_xlim(-121,207); cross.set_ylim(-55,126)
    cross.set_title("Centre stack viewed from the side",loc="left",fontsize=14,color="#202c31",pad=10)
    for name, z, tip, label_z in [("Pixhawk 4",108,42,112),("Pi 5 board",70.8,52.5,79),
                                ("Pi carrier",62.5,44.5,63),("5 V converters",39,10.15,48),
                                ("8-channel board",28.6,60,32),("Reservoir caps",19,10.8,18),
                                ("Frame hub",0,114,1),("Battery allowance",-21,69,-23)]:
        cross.annotate(name,xy=(tip,z),xytext=(122,label_z),fontsize=8.5,color="#29444a",
                       annotation_clip=False,va="center",arrowprops=dict(arrowstyle="-",color="#789196",lw=.8))
    cross.text(-116,-49,"Vertical and horizontal scales match.  Wire looms omitted.",size=8,color="#42565d")
    fig.suptitle("Populated PCB and avionics fit",fontsize=22,weight="bold",x=.065,ha="left",y=.98,color="#202c31")
    fig.text(.065,.915,"11-inch mixed-axis cube   /   KiCad component geometry and installation envelopes",
             size=11,color="#40575e")
    fig.text(.065,.072,"20.3 mm   converter envelope to Pi carrier",fontsize=12,weight="bold",color="#15535b")
    fig.text(.529,.072,"7.7 mm   capacitor envelope above the highest hub feature",fontsize=12,weight="bold",color="#15535b")
    fig.text(.065,.028,"Nominal vertical separations.  Cable bends, soldered leads, fastener heads and cooling airflow require physical fit tests.",
             size=9,color="#52656a")
    fig.subplots_adjust(left=.065,right=.978,bottom=.14,top=.855,wspace=.16)
    fig.savefig(output,dpi=220,bbox_inches="tight",pad_inches=.20,facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcb", type=Path, help="KiCad component GLB exported at board datum 100x100 mm")
    parser.add_argument("--frame", type=Path, default=ROOT/"mechanical/cube/assembly.glb")
    parser.add_argument("--output", type=Path, default=ROOT/"results/cube_integrated.glb")
    parser.add_argument("--figure", type=Path, help="optional populated PCB/avionics fit PNG")
    args = parser.parse_args()
    frame = trimesh.load_scene(args.frame, process=False)
    proxy = [n for n in frame.graph.nodes_geometry if n.startswith("ESC board outline")]
    if len(proxy) != 1:
        raise ValueError("Expected one board outline proxy")
    frame.delete_geometry(frame.graph.get(proxy[0])[1])
    boxes = add_board(frame, args.pcb)
    board = boxes["Omni8_PCB"]
    if not np.allclose(board[0], [-60, -60, 27.5], atol=.15) or not np.allclose(board[1], [60, 60, 29.1], atol=.15):
        raise ValueError(f"PCB does not align with the mechanical datum: {board}")
    groups = {}
    for node in frame.graph.nodes_geometry:
        for group in ("Reservoir capacitor", "Converter envelope", "pi_deck", "hub"):
            if node.startswith(group):
                transform, mesh = frame.graph.get(node)
                pts = trimesh.transform_points(frame.geometry[mesh].vertices, transform)*1000
                groups.setdefault(group, []).extend([pts.min(axis=0), pts.max(axis=0)])
    for group in ("Reservoir capacitor", "Converter envelope"):
        if len(groups.get(group, [])) != (16 if group == "Reservoir capacitor" else 4):
            raise ValueError(f"Missing {group} envelope(s) in frame export")
    def z_extent(items):
        return np.round([np.min(items, axis=0)[2], np.max(items, axis=0)[2]], 3)
    for name, bounds in groups.items():
        print(name, "z [mm]", z_extent(bounds))
    print("Exported board surfaces [mm]", board.round(3).tolist())
    print("KiCad populated geometry z [mm]", z_extent(np.concatenate(list(boxes.values()))))
    print("Maximum library model z [mm]", max((round(b[1,2], 3), ref) for ref,b in boxes.items()))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    frame.export(args.output)
    reread = trimesh.load_scene(args.output, process=False)
    if args.figure:
        args.figure.parent.mkdir(parents=True, exist_ok=True)
        draw_fit(reread, args.figure)
    if not np.allclose(reread.bounds, frame.bounds, atol=1e-6):
        raise ValueError("Scene bounds changed during export")
    print("Reloaded", len(reread.graph.nodes_geometry), "part instances, bounds [m]", reread.bounds.round(4).tolist())


if __name__ == "__main__":
    main()
