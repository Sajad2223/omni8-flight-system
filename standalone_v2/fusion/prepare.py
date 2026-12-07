"""Pack the installed V2 scene and BOM into Fusion's component and selection-set catalog."""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
import re
import struct
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
V2 = HERE.parent
TABLES = V2 / "electronics/production"
PACK = HERE / "Omni8Fusion/assembly.zip"
PRINT = "Make - 3D print"
BUY = "Buy - purchased parts"
CUT = "Make - cut stock"
MACHINE = "Make - machine"
FACTORY = "Supply - factory assembly"
CONTROLLER = "System - controller PCB"
POWER = "System - power distribution"
FRAME = "System - frame"
CAGE = "System - protective cage"
PROP = "System - propulsion"
RADIO = "System - radio"
REF = "Model - engineering envelopes"
ECAD = "Model - KiCad packages"
EDGES = "Material - carbon tube"
HUB = "System - propeller attachment"


def native_tube(mesh, square):
    """Recover the actual axial centre and section orientation of the source hollow tube in mm."""
    vertices = np.unique(mesh.vertices.round(5), axis=0)
    mean = vertices.mean(axis=0)
    _, _, basis = np.linalg.svd(vertices - mean, full_matrices=False)
    a = basis[0]
    t = (vertices - mean) @ a
    mid = mean + (t.max() + t.min()) / 2 * a
    length = float(np.ptp(t))
    od, bore = (10, 8) if square else (5, 3)
    normals = mesh.face_normals
    u = normals[np.flatnonzero(np.abs(normals @ a) < 1e-5)[0]]
    u = u - a * (u @ a)
    u /= np.linalg.norm(u)
    radii = np.linalg.norm(vertices - mid - ((vertices-mid) @ a)[:, None] * a, axis=1)
    expected = od / np.sqrt(2) if square else od / 2
    assert abs(radii.max() - expected) < 0.03, (radii.max(), expected)
    return dict(kind="square" if square else "round", center=mid.tolist(), axis=a.tolist(),
                width_axis=u.tolist(), length=length, od=od, bore=bore)


def part_info(name, table, pcb_ref):
    proc, sys = [], []
    station = None
    layer = ""
    ref = None
    hidden = False
    group = "Central airframe"
    label = name.replace("_", " ")
    if name.startswith(("Populated PCB ", "Footprint envelope ", "can_")):
        ref = pcb_ref
        if ref in table:
            r = table[ref]
            label = f"{ref}  {r['Value']}  ({r['Manufacturer part number']})"
            proc = [BUY, FACTORY]
            sys = [CONTROLLER, ECAD, "Assembly - " + ("SMT" if r["Operation"] == "SMT" else "through hole")]
        elif ref.startswith("J9") and ref != "J905":
            label = ref + "  factory PWM landing"
            proc, sys = [FACTORY], [CONTROLLER]
        else:
            label = {"Laminate": "PCB laminate", "Pads": "Exposed PCB lands",
                     "J905": "J905  wire entry footprint allowance"}[ref]
            proc, sys = [FACTORY], [CONTROLLER]
            if ref == "J905":
                sys.append(REF)
                hidden = True
        group = "Controller - flight and radio"
        if re.fullmatch(r"[A-Z]+[1-8]\d\d", ref):
            station = int(re.search(r"\d", ref).group())
            group = "ESC %d - onboard" % station
            sys.append("System - eight ESCs")
        if name.startswith("Footprint") or name.startswith("can_"):
            sys = [s for s in sys if s != ECAD]
            sys.append(REF)
        if ref in {"Pads", "Laminate"}:
            group = "Controller - board fabrication"
        if ref in {"U904", "J901"}: sys.append(RADIO)
        if ref in {"U902", "U903"}: sys.append("System - sensors")
        if ref in {"U907", "U908"}: sys.append(POWER)
        return group, label, proc + sys, station, "", hidden
    if name.startswith("Factory power "):
        group, label = "Power - factory hardware", name.removeprefix("Factory power ").replace("_"," ")
        proc = [FACTORY]
        sys = [POWER]
        if "carrier" in name or "rail" in name:
            proc.append(MACHINE)
        else:
            proc.append(BUY)
            if "envelope" in name or "terminal" in name: sys.append(REF)
    elif m := re.fullmatch(r"(arm_root|motor_pod|motor_boom)_(\d)_(\d)", name):
        typ, index, copy = m.groups()
        station = int(index) + 4 * (int(copy) - 1)
        proc = [BUY, CUT, EDGES] if typ == "motor_boom" else [PRINT]
        sys = [FRAME, PROP]
        label = f"M{station}  {typ.replace('_',' ')} type {index}"
    elif m := re.fullmatch(r"propeller_(CW|CCW)_(\d)", name):
        hand, copy = m.groups()
        station = 2 * int(copy) - (hand == "CW")
        label = f"M{station}  250 mm propeller {hand}"
        proc, sys = [PRINT], [PROP, "System - propellers", "Rotor - " + hand]
    elif m := re.fullmatch(r"(motor|back_flange|cap|shoulder)_(\d)(?:_(-?1))?", name):
        typ, i, side = m.groups()
        station = int(i)
        label = f"M{i}  " + {"motor":"AIR2216 KV880 motor envelope", "cap":"3 mm retaining cap",
                             "back_flange":"fitted drive flange", "shoulder":"drive shoulder " + str(side)}[typ]
        proc = ["Supply - owner provided"] if typ == "motor" else [BUY] if typ == "shoulder" else [MACHINE]
        sys = [PROP, REF] if typ == "motor" else [PROP, HUB]
        if typ == "back_flange": sys.append("Qualification - sample fit")
    elif name.startswith(("guard_tee_", "guard_corner_", "guard_slip_sleeve_")):
        group, proc, sys = "Protective cage", [PRINT], [CAGE, FRAME]
    elif name.startswith(("edge_", "guard_vertical_", "guard_stay_")):
        group, proc, sys = "Protective cage", [BUY, CUT, EDGES], [CAGE, FRAME]
    elif name.startswith("net_"):
        axis, sign = name.split("_")[1:]
        label = "Net plane " + ("+" if sign == "1" else "-") + "XYZ"[int(axis)]
        group, proc, sys, hidden = "Protective cage", [BUY, CUT], [CAGE, REF], True
    elif name == "carrier_1": proc, sys = [PRINT], [FRAME]
    elif name == "antenna_support_1": proc, sys = [PRINT], [FRAME, RADIO]
    elif name.startswith(("post_", "antenna_post_")):
        proc, sys = [BUY], [FRAME, RADIO if name.startswith("antenna_") else CONTROLLER]
    elif name == "Molex_FPC_antenna":
        proc, sys = [BUY, FACTORY], [RADIO, REF]
    elif name == "pack": label, proc, sys = "4S battery pack envelope", [BUY], [POWER, REF]
    elif name == "north_lead_envelope":
        label, group = "Battery lead bend allowance", "Power - factory hardware"
        proc, sys, hidden = [], [POWER, REF, "Model - clearance only"], True
    else: raise ValueError("Unclassified node: " + name)
    if station:
        group = f"M{station} - mechanical"
        layer = "top" if station % 2 else "bottom"
    return group, label, proc+sys, station, layer, hidden


def copper_parts(path):
    """Restore real board-reference ancestry from KiCad's native scene graph."""
    with path.open('rb') as stream:
        header = stream.read(20)
        assert header[:4] == b'glTF'
        g = json.loads(stream.read(struct.unpack_from('<I',header,12)[0]))
    ids = {}
    def visit(idx, parent):
        row = g["nodes"][idx]
        ref = parent or row.get("name", "")
        if "mesh" in row: ids[idx] = ref
        for child in row.get("children",[]): visit(child, ref)
    for root in g["scenes"][g.get("scene",0)]["nodes"]: visit(root,"")
    # The radial library origin is the lead; can center is half the pitch away.
    cans = {}
    for row in g["nodes"]:
        ref = row.get("name","")
        if re.fullmatch("C[1-8]11",ref):
            x,_,z = row["translation"]
            y = min((-36,-16,16,36),key=lambda value:abs(value+z*1000))
            cans[(round(x*1000,1),y)] = ref
    return ids, cans


def plate_shape(name, mesh):
    path = TABLES / (name.removeprefix("Factory power ") + ".dxf" if "carrier" in name else "busbar_C110.dxf")
    lines = path.read_text().splitlines()
    entities, current = [], {}
    for key, value in zip(lines[::2], lines[1::2]):
        if key == '0':
            if current: entities.append(current)
            current={'type':value}
        else: current[key]=value
    holes = [[float(e['10']),float(e['20']),float(e['40'])] for e in entities if e['type']=='CIRCLE']
    yshift=52 if "positive rail" in name else 66 if "return rail" in name else 0
    for h in holes:h[1]+=yshift
    return dict(kind='plate', bounds=mesh.bounds.tolist(), holes=holes)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("kicad_glb", type=Path, help="Native KiCad GLB with the same origin and node order as the installed assembly")
    args = cli.parse_args()
    native_ids, cans = copper_parts(args.kicad_glb)
    with (TABLES/'component_BOM.csv').open() as f:
        bom = {ref:r for r in csv.DictReader(f) for ref in r['Designators'].split()}
    scene = trimesh.load_scene(V2/'mechanical/results/assembly_populated.glb', process=False)
    groups = defaultdict(list)
    for name in sorted(scene.graph.nodes_geometry):
        transform, geom = scene.graph[name]
        mesh = scene.geometry[geom].copy()
        mesh.apply_transform(transform)
        mesh.apply_scale(1000)
        ref = None
        if name.startswith("Populated PCB "):
            ref = native_ids[int(name.split()[-1])]
            if "_PCB " in name: ref = "Laminate"
            if "_pad " in name: ref = "Pads"
        elif name.startswith("Footprint"): ref = name.split()[2]
        elif name.startswith("can_"):
            x,y = map(float,name.split('_')[1:]); ref = cans[(x,y)]
        group,label,tags,station,layer,hidden = part_info(name,bom,ref)
        tags = set(tags)
        if station: tags.add("Station - M%d"%station)
        if layer: tags.add("Assembly - "+layer+" rotor stations")
        key=(group,label,tuple(sorted(tags)),hidden,ref)
        groups[key].append((name,mesh))
    catalog=[]
    all_refs=set()
    bnds=[]
    with ZipFile(PACK, 'w', compression=ZIP_DEFLATED, compresslevel=4) as out:
        for idx,(key,pieces) in enumerate(sorted(groups.items(),key=lambda item:item[0][:2])):
            group,label,tags,hidden,ref=key
            if ref in bom: all_refs.add(ref)
            ns,meshes=zip(*pieces)
            mesh=trimesh.util.concatenate(meshes)
            bnds.extend(mesh.bounds)
            # Fusion uses a single uniform appearance per hardware body. Distinguish subsystem and process.
            rgb = (mesh.visual.main_color[:3].astype(int)).tolist()
            if ref=='Laminate': rgb=[54,99,75]
            elif ref=='Pads': rgb=[175,153,105]
            elif ref and ref in bom:
                rgb = [78,87,88] if ref.startswith(('U','Q','J','SW')) else [168,146,113] if ref.startswith('C') else [89,99,108]
            row = dict(group=group, name=label,tags=tags,hidden=hidden,source=list(ns),color=rgb)
            if ref:row['ref']=ref
            if EDGES in tags: row["solid"]=native_tube(mesh, "motor_boom" in ns[0])
            elif ns[0].startswith("Factory power ") and MACHINE in tags: row["solid"]=plate_shape(ns[0],mesh)
            else:
                row['mesh']=str(idx)
                v=np.asarray(mesh.vertices/10,dtype='<f4')
                f=np.asarray(mesh.faces,dtype='<i4')
                out.writestr(f'{idx}.v',v.tobytes())
                out.writestr(f'{idx}.i',f.tobytes())
            catalog.append(row)
        bounds=np.array(bnds)
        size=np.ptp(bounds,axis=0)
        assert np.allclose(size,585,atol=.009),size
        assert len(all_refs)==len(bom)==594,bom.keys()-all_refs
        counts=Counter(t for r in catalog for t in r['tags'])
        assert counts[PRINT]==46 and counts[EDGES]==36 and counts['Rotor - CW']==counts['Rotor - CCW']==4
        assert len(scene.graph.nodes_geometry)==sum(len(r['source']) for r in catalog)==874
        meta=dict(items=catalog, nodes=874, bom_refs=594, bounds_mm=[bounds.min(axis=0).tolist(),bounds.max(axis=0).tolist()])
        out.writestr('catalog.json',json.dumps(meta,ensure_ascii=False))
    print(len(catalog),'bodies,',len(counts),'sets,',sum('solid' in i for i in catalog),'analytic solids, 594 BOM references')
    print(dict(sorted(counts.items())))
if __name__=='__main__':main()
