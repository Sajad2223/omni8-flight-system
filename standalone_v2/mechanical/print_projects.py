"""Make two editable Bambu Studio fit projects from verified, exported machine settings."""

import argparse
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile
import xml.etree.ElementTree as ET

import trimesh

CORE = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
PROD = "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"
RELS = "http://schemas.openxmlformats.org/package/2006/relationships"
MODEL_REL = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"
IDENTITY = "1 0 0 0 1 0 0 0 1 0 0 0"
PLACEMENT = "1 0 0 0 1 0 0 0 1 128 128 0"


def xml(el):
    return ET.tostring(el, encoding="utf-8", xml_declaration=True)


def projects(settings, out):
    required = {
        "printer_model": "Bambu Lab P1S",
        "curr_bed_type": "Textured PEI Plate",
        "enable_support": "1",
        "wall_loops": "6",
        "brim_width": "5",
        "sparse_infill_density": "99%",
    }
    if (
        any(settings.get(k) != v for k, v in required.items())
        or "PETG" not in settings["filament_type"]
    ):
        raise ValueError("Expected the verified P1S PETG fit-print profile.")
    for hand in ("CW", "CCW"):
        label = "V2 printed rotor " + hand + " - PETG fit article"
        mesh = trimesh.load_mesh(out / "stl" / f"propeller_{hand}.stl")
        part = ET.Element("model", unit="millimeter", xmlns=CORE)
        obj = ET.SubElement(
            ET.SubElement(part, "resources"), "object", id="1", type="model"
        )
        geo = ET.SubElement(obj, "mesh")
        vs = ET.SubElement(geo, "vertices")
        for x, y, z in mesh.vertices:
            ET.SubElement(vs, "vertex", x=f"{x:.8g}", y=f"{y:.8g}", z=f"{z:.8g}")
        fs = ET.SubElement(geo, "triangles")
        for a, b, c in mesh.faces:
            ET.SubElement(fs, "triangle", v1=str(a), v2=str(b), v3=str(c))
        ET.SubElement(part, "build")
        assembly = ET.Element(
            "model",
            {
                "unit": "millimeter",
                "xmlns": CORE,
                "xmlns:p": PROD,
                "requiredextensions": "p",
            },
        )
        for key, value in [
            ("Application", "BambuStudio-02.09.01.70"),
            ("BambuStudio:3mfVersion", "1"),
            ("Title", label),
        ]:
            ET.SubElement(assembly, "metadata", name=key).text = value
        ob = ET.SubElement(
            ET.SubElement(assembly, "resources"), "object", id="2", type="model"
        )
        ET.SubElement(
            ET.SubElement(ob, "components"),
            "component",
            {
                "p:path": "/3D/Objects/Rotor.model",
                "objectid": "1",
                "transform": IDENTITY,
            },
        )
        ET.SubElement(
            ET.SubElement(assembly, "build"),
            "item",
            objectid="2",
            transform=PLACEMENT,
            printable="1",
        )
        conf = ET.Element("config")
        ob = ET.SubElement(conf, "object", id="2")
        for k, v in [("name", label), ("extruder", "1")]:
            ET.SubElement(ob, "metadata", key=k, value=v)
        p = ET.SubElement(ob, "part", id="1", subtype="normal_part")
        ET.SubElement(p, "metadata", key="name", value=label)
        plate = ET.SubElement(conf, "plate")
        for k, v in [
            ("plater_id", "1"),
            ("plater_name", "PETG fit article"),
            ("locked", "false"),
        ]:
            ET.SubElement(plate, "metadata", key=k, value=v)
        instance = ET.SubElement(plate, "model_instance")
        for k, v in [("object_id", "2"), ("instance_id", "0"), ("identify_id", "1")]:
            ET.SubElement(instance, "metadata", key=k, value=v)
        types = ET.Element(
            "Types",
            xmlns="http://schemas.openxmlformats.org/package/2006/content-types",
        )
        for ext, mime in [
            ("model", "application/vnd.ms-package.3dmanufacturing-3dmodel+xml"),
            ("rels", "application/vnd.openxmlformats-package.relationships+xml"),
            ("config", "application/octet-stream"),
        ]:
            ET.SubElement(types, "Default", Extension=ext, ContentType=mime)

        def rel(target):
            root = ET.Element("Relationships", xmlns=RELS)
            ET.SubElement(
                root, "Relationship", Target=target, Id="rel-1", Type=MODEL_REL
            )
            return xml(root)

        path = out / f"P1S_PETG_fit_{hand}.3mf"
        with ZipFile(path, "w", compression=ZIP_DEFLATED, compresslevel=6) as z:
            for name, content in [
                ("[Content_Types].xml", xml(types)),
                ("_rels/.rels", rel("/3D/3dmodel.model")),
                ("3D/3dmodel.model", xml(assembly)),
                ("3D/_rels/3dmodel.model.rels", rel("/3D/Objects/Rotor.model")),
                ("3D/Objects/Rotor.model", xml(part)),
                ("Metadata/model_settings.config", xml(conf)),
                ("Metadata/project_settings.config", json.dumps(settings, indent=1)),
            ]:
                z.writestr(name, content)
        print(path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "settings",
        type=Path,
        help="Bambu Studio exported project_settings.config, or an existing editable fit .3mf",
    )
    parser.add_argument(
        "--results", type=Path, default=Path(__file__).resolve().parent / "results"
    )
    args = parser.parse_args()
    if args.settings.suffix.lower() == ".3mf":
        with ZipFile(args.settings) as project:
            setting = json.loads(project.read("Metadata/project_settings.config"))
    else:
        setting = json.loads(args.settings.read_text())
    projects(setting, args.results)
