"""Autodesk Fusion entry point. Build an independent local copy of the assembled Omni8 V2."""
import array
from collections import defaultdict
import json
import os
from pathlib import Path
import tempfile
import traceback
from zipfile import ZipFile

import adsk.core
import adsk.fusion

HERE = Path(__file__).resolve().parent
DESTINATION = HERE.parent / "Omni8_Standalone_V2.f3d"
TITLE = "Omni8 Standalone V2"


def vector(xyz):
    return adsk.core.Vector3D.create(*xyz)


def point(mm):
    return adsk.core.Point3D.create(*(a / 10 for a in mm))


def axial_ends(center, direction, length):
    return [point([v + sign * u * length / 2 for v,u in zip(center,direction)]) for sign in (-1,1)]


def make_solid(comp, spec):
    """Native Fusion solids in internal cm. Source machining and tube specifications use mm."""
    brep = adsk.fusion.TemporaryBRepManager.get()
    difference = adsk.fusion.BooleanTypes.DifferenceBooleanType

    def box(mid, u, v, size):
        frame = adsk.core.OrientedBoundingBox3D.create(point(mid),vector(u),vector(v),*(dim/10 for dim in size))
        return brep.createBox(frame)

    if spec["kind"] == "plate":
        low, high = spec["bounds"]
        mid = [(a+b)/2 for a,b in zip(low,high)]
        result = box(mid,[1,0,0],[0,1,0],[b-a for a,b in zip(low,high)])
        for x,y,r in spec["holes"]:
            drill = brep.createCylinderOrCone(point([x,y,low[2]-1]),r/10,point([x,y,high[2]+1]),r/10)
            if not brep.booleanOperation(result,drill,difference):raise RuntimeError("Plate hole failed")
    else:
        mid, axis, length = spec["center"],spec["axis"],spec["length"]
        def section(width, depth):
            if spec["kind"] == "square":
                return box(mid,axis,spec["width_axis"],[depth,width,width])
            a,b = axial_ends(mid,axis,depth)
            return brep.createCylinderOrCone(a,width/20,b,width/20)
        result = section(spec["od"],length)
        if not brep.booleanOperation(result,section(spec["bore"],length+2),difference):
            raise RuntimeError("Tube bore failed")
    return comp.bRepBodies.add(result)


def appearance_factory(app, design):
    """Use a local plain-colour paint if available, preserving Geometry display on every install."""
    template = None
    for lib in app.materialLibraries:
        for name in ("Paint - Enamel Glossy (White)", "Plastic - Matte (White)", "Plastic - ABS (White)"):
            try:
                template = lib.appearances.itemByName(name)
            except RuntimeError:
                continue
            if template:break
        if template:break
    cache = {}
    def appearance(rgb):
        key = tuple(rgb)
        if template is None:return None
        if key in cache:return cache[key]
        ap = design.appearances.addByCopy(template,"Omni8 RGB %02X%02X%02X"%key)
        properties = ap.appearanceProperties
        prop = None
        for identifier in ("opaque_albedo","generic_diffuse","paint_color"):
            try:
                candidate = properties.itemById(identifier)
                prop = adsk.core.ColorProperty.cast(candidate) if candidate else None
            except RuntimeError:
                continue
            if prop:break
        if not prop:
            for p in properties:
                if p.name == "Color":
                    prop=adsk.core.ColorProperty.cast(p)
                    if prop:break
        if prop:prop.value = adsk.core.Color.create(*rgb,255)
        cache[key] = ap if prop else None
        return cache[key]
    return appearance


def build_design(app, work, log):
    with ZipFile(HERE/"assembly.zip") as payload:
        catalog=json.loads(payload.read("catalog.json"))
        doc=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        doc.name=TITLE
        design=adsk.fusion.Design.cast(app.activeProduct)
        if not design:raise RuntimeError("Fusion did not create a Design document")
        if hasattr(design,"designIntent") and hasattr(adsk.fusion,"DesignIntentTypes"):
            choice=adsk.fusion.DesignIntentTypes.HybridDesignIntentType
            if design.designIntent!=choice:design.designIntent=choice
        design.designType=adsk.fusion.DesignTypes.DirectDesignType
        root=design.rootComponent
        root.description="585 mm caged aircraft. FLU body axes. Geometry includes engineering envelopes. Selection sets overlap."
        root.attributes.add("Omni8","source","Standalone V2 assembled geometry; "+str(catalog["nodes"])+" scene instances")
        transform=adsk.core.Matrix3D.create()
        groups={}
        filters=defaultdict(list)
        color=appearance_factory(app,design)
        set_checks={}
        for n,item in enumerate(catalog["items"],1):
            group=item["group"]
            if group not in groups:
                occ=root.occurrences.addNewComponent(transform)
                occ.component.name=group
                groups[group]=occ
            occ=groups[group]
            component=occ.component
            if "solid" in item:
                body=make_solid(component,item["solid"])
            else:
                idx=item["mesh"]
                vertices=array.array("f",payload.read(idx+".v")).tolist()
                indices=array.array("i",payload.read(idx+".i")).tolist()
                body=component.meshBodies.addByTriangleMeshData(vertices,indices,[],[])
            if not body:raise RuntimeError("Unable to create "+item["name"])
            body.name=item["name"]
            tint=color(item['color'])
            if tint:body.appearance=tint
            if item["hidden"]:body.isLightBulbOn=False
            body.attributes.add("Omni8","source",json.dumps(item["source"]))
            body.attributes.add("Omni8","filters"," | ".join(item["tags"]))
            proxy=body.createForAssemblyContext(occ)
            if not proxy:raise RuntimeError("Unable to create selectable occurrence context for "+body.name)
            for tag in item["tags"]:filters[tag].append(proxy)
            if n%50==0:
                log("Building %d / %d bodies"% (n,len(catalog["items"])))
                adsk.doEvents()
        for name in sorted(filters):
            entities=filters[name]
            sel=design.selectionSets.add(entities,name)
            if not sel or len(sel.entities)!=len(entities):raise RuntimeError("Selection set mismatch: "+name)
            set_checks[name]=len(sel.entities)
        root.attributes.add("Omni8","selectionCounts",json.dumps(set_checks))
        viewport=app.activeViewport
        camera=viewport.camera
        camera.isSmoothTransition=False
        camera.eye=point([920,-1250,785])
        camera.target=point([0,0,0])
        camera.upVector=vector([0,0,1])
        camera.isFitView=True
        viewport.camera=camera
        viewport.refresh()
        log("Exporting Fusion archive")
        with tempfile.TemporaryDirectory(dir=work) as staging:
            intermediate=Path(staging)/DESTINATION.name
            options=design.exportManager.createFusionArchiveExportOptions(str(intermediate),root)
            if not design.exportManager.execute(options):raise RuntimeError("Fusion archive export returned false")
            if not intermediate.is_file() or intermediate.stat().st_size<10000:raise RuntimeError("Empty native archive")
            os.replace(intermediate,DESTINATION)
        bounds=root.boundingBox
        extents=[(getattr(bounds.maxPoint,k)-getattr(bounds.minPoint,k))*10 for k in ('x','y','z')]
        report=dict(archive=str(DESTINATION),groups=len(groups),bodies=len(catalog["items"]),sets=set_checks,
                    bounds_mm=extents,bom_references=catalog["bom_refs"],document=doc.name)
        (work/"fusion_build_report.json").write_text(json.dumps(report,indent=2))
        log("Complete. %d bodies, %d selection sets. Bounds %s mm."%(len(catalog["items"]),len(filters),extents))


def run(context):
    app=adsk.core.Application.get()
    # Keeping scratch files in the project makes a failed run inspectable without touching the active document.
    project=HERE.parent.parent.parent
    work=project/"tmp"/"v2_fusion"
    work.mkdir(parents=True,exist_ok=True)
    path=work/"fusion_build.log"
    path.write_text("")
    def log(message):
        with path.open("a") as f:f.write(message+"\n")
        app.log(message)
    try:
        log("Opening a new Omni8 document")
        build_design(app,work,log)
    except Exception:
        log(traceback.format_exc())
        app.userInterface.messageBox("Omni8 model import stopped. The open source document is preserved.\n"+str(path)+"\n\n"+traceback.format_exc()[-1700:])
