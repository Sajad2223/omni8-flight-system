# Standalone V2 in Autodesk Fusion

Open the local **Omni8_Standalone_V2.f3d** in Fusion with File → Open → Open from my computer. The design uses millimetre dimensions and a body frame with +X forward, +Y left and +Z upward. Expand the Browser to explore the central airframe, protective cage, battery hardware, controller and eight paired ESC/mechanical stations. Bodies for fitted circuit components carry their KiCad reference, value and manufacturer part number.

## Use the filters

Expand **Selection Sets** in the design Browser. Hover a saved set and click its selection icon (or use its Select command) to select its member bodies. To inspect an entire subsystem, expand the matching Browser component and use its visibility eye or Isolate command. For an overlapping set spanning components, select its members and apply Show/Hide to the selection. A station filter includes its mechanical assembly and the corresponding PCB motor channel. Activate another set to replace the selection.

| What to find | Selection set |
|---|---|
| All 46 installed print instances | Make - 3D print |
| 36 carbon tubes and six cut mesh panels | Make - cut stock |
| Drive flanges, retaining caps, drilled plates and busbars | Make - machine |
| Bought hardware and electronics | Buy - purchased parts |
| Electronics and assemblies the board supplier provides | Supply - factory assembly |
| The user's eight existing motors | Supply - owner provided |
| Flight computer and electronics | System - controller PCB |
| PCB-mounted motor channels, sensors, or radio parts | System - eight ESCs / System - sensors / System - radio |
| Eight propellers or one hand only | System - propellers / Rotor - CW / Rotor - CCW |
| One station and its ESC | Station - M1 through Station - M8 |
| Upper or lower mechanical stations | Assembly - top rotor stations / Assembly - bottom rotor stations |
| Factory placement method | Assembly - SMT / Assembly - through hole |
| Parts needing sampled motor interfaces | Qualification - sample fit |
| Approximated shape or reserved space | Model - engineering envelopes / Model - clearance only |

Selection sets overlap. A bought tube is also cut, an SMT chip is both bought and factory assembled, and the motor bodies represent hardware the owner already has. Use the [assembly print list](../mechanical/results/print_list.csv), [tube cuts](../mechanical/results/tube_cuts.csv), [electronics BOM](../electronics/production/component_BOM.csv) and [factory hardware BOM](../electronics/production/hardware_BOM.csv) for quantities and purchase decisions. Open the [mechanical guide](../mechanical/README.md) for net lacing, screws, straps, adhesive, leads and other materials whose detailed geometry is omitted. The laptop radio, programming probes and printed stationary hub gauge are external to the installed aircraft.

## Model fidelity

The catalog preserves 874 placed source shapes as 762 individually named bodies. Separate KiCad patches belonging to the same device are merged. The model covers all 594 fitted electronic BOM references, including both missing sensor/radio package envelopes and eight reservoir-can envelopes. The remaining numeric MOSFET model labels have been mapped back to the correct Q designators through the original KiCad GLB hierarchy. The pad artwork is a single body. Exterior documentation shapes distinguish net-plane positions, lead bend clearance and the J905 footprint from fitted material.

The 36 hollow carbon tubes and four drilled G10/copper plates or rails are analytic Fusion BRep solids. Other parts are selectable 3D meshes at their actual installed positions. Their editable design sources are the [frame generator](../mechanical/frame.py), [propeller generator](../mechanical/propeller.py) and [KiCad project](../electronics/Omni8Standalone.kicad_pro). The 585 mm cube encloses the model. Fusion's automatic mass cannot represent the full planned vehicle because mesh parts, allowances, wiring, materials and the sample-fitted rotating hardware differ from physical hardware. Use the guide's mass budget and weigh the finished assemblies.

## Rebuild the Fusion file

The script and prepared payload under **Omni8Fusion/** run inside Fusion with its embedded Python and built-in API. In Utilities → Scripts and Add-Ins, add the existing script folder and run **Omni8Fusion**. It creates a new unsaved design and exports a local native archive beside the script folder. A successful rerun replaces that generated local archive. Save any separately edited revision under a distinct name before rebuilding. Fusion does not require a cloud project for this script's output. The script records progress and its model/selection verification under the repository's `tmp/v2_fusion/` directory.

To refresh the payload after an engineering change, regenerate the mechanical assembly and its KiCad GLB together as described in the mechanical guide. With NumPy and trimesh installed, run the following from the UAV project root, pointing to the same KiCad export used for the integrated scene. The generator checks the 594 BOM references, all source instances, printed and stock quantities, bounds and both propeller hands before writing the payload.

```sh
python3 standalone_v2/fusion/prepare.py tmp/v2-board-export/board.glb
```

The saved sets use Fusion’s product-level selection set collection. Every entry targets a body proxy in the root assembly context. [Autodesk selection sets](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_Design_selectionSets.htm) · [Autodesk mesh API example](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/MeshBodySample_Sample.htm)
