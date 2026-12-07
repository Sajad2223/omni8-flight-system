# Printed rotor and onboard cage

The 585 mm cube carries the eight original AIR2216/KV880 motors, one 144 mm controller board and a 4S pack below the carrier. Each original, two-blade propeller prints as **one piece** on the P1S. Four use the CW geometry and four its exact mirror. Their hub centres sit at the eight combinations of ±138 mm along the body axes. All eight sit inside six laced mesh panels. The supplied rotor files are ready for fit printing and testing in a separate fragment-containment enclosure. Their allowable operating speed and service life require test data. [Airframe layout](results/layout.png) · [Printable parts](results/print_list.csv) · [CW propeller STL](results/stl/propeller_CW.stl) · [CCW propeller STL](results/stl/propeller_CCW.stl)

## What to print first

1. Print the stationary hub gauge in PETG for the machine shop. Have the shop fit its rotor-side register and cap to one actual motor and this gauge. The owner can supply the unmodified motor directly. [Stationary gauge](results/stationary_hub_gauge.stl) · [Interface drawing](results/propeller_interface.png) · [Cap DXF](results/metal_drive_cap_3mm.dxf)
2. Print the complete CW propeller in PETG as a handling and assembly sample. It arrives diagonal in the STL, with a bounding box of about **180.2 × 180.2 × 15.23 mm**. Keep the two blades in one print. Enable support under both faces as needed, with a brim. Bambu Studio 02.09.01.70 successfully sliced both hands at 95 layers for a P1S 0.4 mm nozzle, textured PEI, generic PETG, 0.16 mm layers, six walls, 99% cubic infill and normal build-plate supports. The two included 3MF projects reopened and sliced using their embedded settings. Their respective estimates are 2 h 17 min / 43.03 g and 2 h 18 min / 43.11 g including supports and startup material. Both files contain editable mesh and stock machine/filament profiles. Printer toolpaths are generated locally when you slice. [CW Bambu Studio fit project](results/P1S_PETG_fit_CW.3mf) · [CCW Bambu Studio fit project](results/P1S_PETG_fit_CCW.3mf) Slice using the machine, plate and filament actually installed. This slicing run establishes bed fit and toolpath generation.
3. Print one type 1 foot and pod. Match the front/rear relief and motor-hole spacing before cutting all the booms. The proposed hardware uses opposing 16 mm and 19 mm M3 pairs, based on the original motor drawing. Supply a bolt sample with the motor if the shop is inspecting the permissible engagement. Excess depth can reach a winding. [Motor installation table](results/rotor_installation.csv) · [Original motor drawing](https://media.digikey.com/pdf/Data%20Sheets/Seeed%20Technology/108990080_Web.pdf)

## Rotor geometry and retention

The propeller is a new 250.01 mm design with twisted, centrally symmetric sections. Each chord has a rounded edge at both ends. An edge that trails during positive thrust becomes the leading edge after reversal. The 12 editable span stations define chord, full thickness and pitch. The nominal airfoil pitch approaches 125 mm over the outer span. The two blades and the two drive holes repeat after 180° rotation about the shaft. The matched hand is a geometric mirror. Choose the positive spin when viewing the rotor from the outboard tip of its axis toward the motor. Verify the actual force/torque sign in the fixture. [Editable propeller and models](propeller.py)

| Interface | Design dimensions and operation |
|---|---|
| Printed hub | Ø31 mm by 6.80 mm thick, Ø8.25 central bore, two Ø4.25 mm holes at (0, ±9) mm. The planes clamped by the metal cap and flange are flat. Gauge, clean and inspect the holes after support removal. |
| Rear metal face | Ø26 × 6 mm flange with a concentric Ø7.98 mm pilot projecting 6.50 mm. Two M3 applications on Ø18 mm pitch circle, with Ø4.15 × 1.2 mm shoulder relief from the propeller side. Metal grade, concentricity, bearing surface finish and final thread engagement go on the shop drawing for the specific bell. |
| Front capture cap | Ø26 × 3.00 mm metal, Ø8.50 through-bore, two Ø4.25 holes at ±9 mm. The supplied DXF is the cut profile in millimetres. Face and deburr the part and balance it with its mating rotor. |
| Two drive shoulders | Ø4 mm metal shoulder on 10 mm nominal grip with an M3 thread. KIPP K0705.04X10 is a size reference. The grip passes through the 3.00 mm cap and 6.80 mm polymer hub. At nominal thickness it enters the rear pocket 0.20 mm. Check clamp contact before shoulder bottoming, full steel engagement, screw-tip clearance, bolt locking, fretting and polymer creep after humidity and hot conditioning. The shoulders transmit signed torque, and the bolted cap provides axial capture. [Shoulder screw drawing](https://us.c.misumi-ec.com/book/HKL1_USA_01/pdf/1812.pdf) |
| Motor side of metal drive | Original motor has a stepped M6 nose with 9.5 mm total projection per the manufacturer. Its pitch, usable threads, shoulder and structural keys remain unmeasured. The shop must identify a positive torque-transfer feature **at the bell as well as at the propeller**, and independent axial capture suited to both directions. Determine whether the shaft can be replaced with a keyed, flanged metal shaft while preserving bearing fit/preload. A friction-only threaded extension cannot qualify on the supplied evidence. Inspect both shaft hands on the set of eight. No polymer thread or purchased propeller is required. |
| Assembly datum | The generator places the printed hub midplane 44.0 mm beyond the motor mounting face. The catalogue bell face is 32 mm forward of that mount. Return the measured midplane station, axial/radial runout and finished adapter mass with the first article. Edit `motor_face_to_prop_midplane_mm` and regenerate if the adapter changes the station. |

The sample-fit metal part remains an engineering interface. The motor-side back of the flange, screw-tip exit and motor bearing geometry have to agree with the physical sample before spinning. The CAD visual shows the front clamp, shoulders and hub register. [Rotor section drawing](results/propeller_interface.png)

## Frame and board assembly

| Stock or fitting | Quantity and installation |
|---|---|
| Printed parts | 46 installed pieces including eight rotors. Use the quantities per design in the CSV. A separate stationary gauge is available for shop inspection. [Print quantities](results/print_list.csv) |
| Motor booms | Eight pieces of square 10 mm OD / 8 mm ID carbon tube. Each end enters a 22 mm bonded square socket. Bores are 10.45 mm across the flats. Cut stock with kerf allowance and test the actual tube corner radius and adhesive. [Tube cut lengths](results/tube_cuts.csv) |
| Enclosure | 5 mm OD / 3 mm ID carbon tube in 28 pieces. Twelve low-stretch bracing cords cross the six faces. Six panels of nonmetallic knotless mesh have approximately 12 mm openings and 572 mm working edge lengths. Start from roughly 610 mm squares and hem around the rods, keeping ties outside. Buy at least 10 m of diagonal cord and roughly 15 m of perimeter lacing. One panel must unlatch for pack servicing. Inspect all seams for rotor and cable clearance. |
| Root and pod retention | 16 M3 through-bolts for the arm feet, washers and metal prevailing-torque nuts. The locating nib keys each root into the carrier. Start with M3×14 or ×16 and verify actual stack. Use 32 M3 screws for motors, matched to the pod’s 4.8 mm flange and measured safe thread depth. |
| Electronics | Four insulating Ø6 mm M3 supports, nominally 21.9 mm from carrier top to PCB underside. Use a 22 mm spacer and compensate the measured 0.1 mm in a tolerance check. Board hole pattern is 108 × 108 mm. Two additional 14 mm insulating spacers above the south pair support the antenna bracket. The battery fits a 138 × 47 × 36 mm body allowance under the central rails, on a 1.2 mm pad with two 12 mm straps. The pack and battery connector require service access. |
| Antenna | Sole electronics board carries U.FL. The printed two-post bracket supports a 79 × 10 mm adhesive Molex 1052620003 FPC on its dielectric face behind the south edge. Dress the 200 mm coax around the bracket with strain relief and a service loop. Keep metal clips, CF-filled prints and power conductors away from the radiator. Verify match, link loss in multiple orientations, and antenna lead retention with the actual cage. [Molex antenna](https://www.molex.com/en-us/products/part-detail/1052620003) |

Use PETG for first assembly fits. For structural motor pods and roots, dry PA6-CF is a candidate for coupon and restrained load tests. Configure the P1S with suitable hardened wear parts and the filament maker's nozzle, drying and environmental instructions. Use an electrically insulating polymer for the carrier, antenna support and PCB hardware. PLA Aero's foamed structure and variable density make it a poor choice for a high-speed rotor or loaded motor socket. Keep PLA Tough Plus for early fits unless its particular conditioning, layer adhesion and fatigue behavior are characterized. Material-specific rotor qualification must include the blade-to-hub transition, the stepped printed airfoil edges and both drive holes. [Bambu filament guide](https://cdn1.bambulab.com/filament/filament-guide/wksdyyzd8n9/filament-guide-en.pdf) · [P1S specifications](https://cdn1.bambulab.com/documentation/quick-start-59b0cefdc0fc4/P1S/English%20version-Quick%20Start%20Guide%20for%20P1S.pdf)

Dry-fit the carrier with +x forward, +y left and +z up. At the clock position in the installation table, fit the matching root above or below the deck, insert the keyed boom and fit its matching indexed motor pod. Jig the eight hub centres and directions from the table with dummy arbors before adhesive cures. Track each motor number and hand. The two mating M3 screw pairs lie on the radial and cross-radial axes. After bonding, confirm direction, insertion depth, load/unload deflection and residual movement. Printed sockets require pull, bend and torsion tests with the exact adhesive, carbon tube surface and polymer conditioning.

Assemble the upper and lower guard squares on a jig at ±286 mm tube coordinates. Across a square, the tube centrelines are 572 mm apart. Install 18.2 mm of tube per pocket in the corner and tee nodes. Slide the 36 mm sleeves fully aside, butt the split spans, centre the sleeves over each joint and bond at roughly 17.7 mm insertion per side. Join upper/lower post halves through the four mid-height tees. Tie the four diagonal hub stays into those tees. Lace and tension the mesh and cross cords last. With motors unplugged, use a full-scale rigid swept gauge to measure both inward fabric displacement and clearance to the leads in every bay.

The board sits with its underside at z = 24.0 mm and mounting holes at (±54, ±54) mm. The battery-star/fuse/shunt structure occupies the +y edge. The SWD header and flight electronics sit on the −y edge. Keep the programmer plug removable. Tie motor phase wires to the frame close to each bank, outward past the nearest post before turning to the arm. Lower-arm leads descend around a clear carrier perimeter sector. Insulate all contacts near the carbon booms. Coil excess coax on the dielectric support, with a gentle bend and clear of rotating hubs. The CAD reserves equipment and power-lead space. The final dressed harness, net movement, antenna coax and connector extraction are physical fit tests. [Mechanical geometry](geometry.json) · [Numerical clearances](results/checks.json)

## Installed clearances

The as-modeled 585 × 585 × 585 mm assembly has 343.6 g of frame prints at an assumed effective density of 1.10 g/cm³ and 224.3 g of carbon stock at 1.60 g/cm³. Add 238.1 g for eight solid propellers at 1.09 g/cm³ before adapters. Fasteners, metal drives, mesh, cords, adhesives, precision hardware, cabling and pack require separate weighing. The board's populated model registers on its 108 mm hole pattern. The north shunt/fuse carrier includes a 34 mm height allowance above board top. [Populated assembly](results/assembly_populated.glb) · [PCB installation drawing](results/board_installation.png) · [PCB clearance results](results/populated_fit.json)

| Nominal CAD bound | Clearance |
|---|---:|
| Rotating blade and fastener envelopes to any other stationary hardware | 10.35 mm |
| Rotating envelope to modeled KiCad components or documented footprint/height allowances | 22.04 mm |
| Rotating envelope to structural arms and cage members | 26.25 mm |
| Rotating envelope to a nominal taut mesh plane | 25.22 mm |
| Rotating envelope to another rotor | 68.94 mm |
| Axial clearance of polymer blade envelope from its own motor bell face | 4.38 mm |

The solver encloses triangles of the original propeller in radial bands with outward-rounded radii and axial heights. It includes the central metal shoulders and cap. The own-bell value uses the full blade axial half-envelope over the whole motor face and the assumed 44 mm mounting datum. The 6 mm rear adapter flange is deliberately nearer the bell. Actual motor-side drive features and screw-tip exit need inspection. As an illustrative displacement budget, 1 mm measured runout allowance, 2 mm build displacement and 3 mm combined blade/arm flex would use 6 mm in their worst direction. This would leave 4.35 mm to other fixed hardware, 19.22 mm before net deflection, and 56.94 mm between two displaced rotors. Apply actual local deflections at the root, bell and structure and verify the two distinct rotating assemblies. A 1° shaft-axis error alone displaces a 125 mm tip about 2.18 mm. These allowances require physical tests.

## Rotor load and aerodynamic checks

At an assumed solid density of 1.09 g/cm³, each rotor is **29.76 g** and the polar inertia is **9.785 × 10⁻⁵ kg m²**. The mathematical model's centre of mass is on-axis. Printed specimens still need static and dynamic balance including cap, screws and adapter. Beyond the x = 18 mm station, each blade carries 11.82 g with its centroid at 57.7 mm. The nominal elliptical section there measures 149.54 mm².

| Illustrative speed | Tip speed | Centrifugal force on one section at 18 mm | Nominal axial stress | Total energy of rotating printed part |
|---|---:|---:|---:|---:|
| 3,000 rpm | 39.3 m/s | 67 N | 0.45 MPa | 4.83 J |
| 6,000 rpm | 78.5 m/s | 269 N | 1.80 MPa | 19.3 J |
| 9,000 rpm | 117.8 m/s | 606 N | 4.05 MPa | 43.5 J |

These loads are derived from the actual mesh and `F = m r ω²`. Local stress at pores, holes or layer interfaces, cyclic blade bending and hub creep can exceed this mean tensile stress. Aerodynamic torque and the motor rotor inertia also matter. A reversal from +6,000 to −6,000 rpm in 0.15 s needs **0.82 N m average net inertial torque** for the printed prop alone. At a constant 0.15 N m *net* torque it would take about 0.82 s. Reproduce allowable reversal rate, neutral behaviour and latency from dynamometer measurements before setting the controller model.

A 220-annulus static blade-element/momentum calculation uses the actual chord and twist, no swirl, 1.225 kg/m³ air and a finite tip-loss factor. Two hypothetical section polars bracket a sensitivity study, with lift slopes 3.5 and 5.5 per radian, lift magnitude cap 1.0, base drag 0.055 or 0.025, and an additional `0.10 Cl²` drag term. The model has no wind-tunnel polar for the printed roughness, no motor/electrical model, no neighbouring rotor inflow and no cage wake. The symmetric geometry assigns the same magnitude to the opposite sign. A real printed part and its inflow may behave differently in reverse. [Calculation](propeller.py) · [Blade-element formulation background](https://web.mit.edu/drela/Public/web/qprop/qprop_theory.pdf)

| Illustrative speed | Forward thrust magnitude, two assumed polars | Required shaft power |
|---|---:|---:|
| 6,000 rpm | 3.28–4.45 N | 48–54 W |
| 8,000 rpm | 5.84–7.91 N | 115–127 W |
| 10,000 rpm | 9.12–12.35 N | 224–248 W |

An AIR2216/KV880 has a published 16 A/260 W limit for 180 seconds. Electrical input power exceeds shaft power. The 10,000 rpm row is a sensitivity point. Only measured shaft load, input power, actual stress, balance and vibration can establish an operating limit. Use the all-attitude thrust requirements at the **weighed** aircraft mass in the main design before choosing the installed command limits. [Motor catalogue](https://media.digikey.com/pdf/Data%20Sheets/Seeed%20Technology/108990080_Web.pdf)

## Acceptance before enclosed powered testing

- Establish the print lot, material conditioning, layer direction, physical mass/imbalance, hole condition and clean clamping faces. Inspect support removal and thin edges. Characterize destructive static, modal, fatigue and overspeed specimens from the exact process, including wet/dry conditions for nylon. Derive operating limits and inspection/replacement intervals from the limiting specimen and documented uncertainty. Printed-material datasheets alone cannot set an allowable RPM. [Experimental printed propeller characterization](https://doi.org/10.1139/juvs-2014-0019)
- Use a protected, remotely operated thrust stand with a fragment barrier sized for the tested energy, shaft and complete rotor assembly. Measure signed RPM, axial force, torque, electrical input, vibration, temperature, clamp slip and blade tip displacement for both hands and directions. Reinspect screw witness marks, pilot fit and root cracks after reversals. Verify actual peak loads, recovery from zero and hot-motor behaviour before releasing any operating envelope.
- Use qualified thrust, torque and current bounds at low pack voltage. Weigh the complete aircraft. Measure its CG and rotor axes with the actual adapter and motor leads. Grip-test the boom sockets under combined signed load, then measure displacement of guard nets under the specified contact load and restrained thrust. The textile cube limits incidental obstacle contact. Containing fragments requires the separate test fixture.
- Keep the eight flight specimens individually identified. A previous passed lot cannot establish the allowable speed for a new print setting or material lot. If positive shaft retention, stress/vibration margins or thrust reserve do not qualify, keep this as a bench article and revise the identified component.

## Regenerate

Use Python 3, NumPy, SciPy, trimesh, manifold3d, shapely and matplotlib. The sources use machine units in mm and write GLB in metres. `results/` contains structural STL files, rotor meshes, the fit gauge, metal cap profile, quantity/cut tables and dimensional checks. The source computes finite swept blade envelopes from the actual triangles and checks them against the structure, board, pack and adjacent rotors. It checks every STL after re-import for a closed, single positive solid and checks the P1S exclusion zone with a 5 mm brim.

```sh
python3 standalone_v2/mechanical/frame.py
mkdir -p tmp/v2-board-export
kicad-cli pcb export glb --user-origin 100x100mm --no-dnp --include-pads --subst-models -o tmp/v2-board-export/board.glb standalone_v2/electronics/Omni8Standalone.kicad_pcb
python3 standalone_v2/mechanical/pcb_integration.py tmp/v2-board-export/board.glb
```

Regenerate both after a board, propulsion or motor-adapter change. Use the verified fit project's stored settings to regenerate both slicer projects after changing a propeller. Keep a copy of one verified 3MF or its `Metadata/project_settings.config` before starting a new result directory.

```sh
python3 standalone_v2/mechanical/print_projects.py standalone_v2/mechanical/results/P1S_PETG_fit_CW.3mf
```

The KiCad export requires the KiCad 10 model library and project footprint libraries. The populated render includes available component models, explicit placements/envelopes for unavailable/custom parts, and the actual vendor DXF profiles of both G10 decks and both C110 distribution rails. The rail bodies sit +10 to +13 mm from board top and the plates start at +8 and +20 mm. Shunt, fuse and stud heads are outer envelopes. The frame-only clearance calculation retains the larger +34 mm north service volume. [Populated assembly](results/assembly_populated.glb) · [Board-fit checks](results/populated_fit.json)
