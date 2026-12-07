# Omni8 controller · engineering quotation

Open **Omni8.kicad_pro** in KiCad 10. The root schematic shows the instrumentation and avionics branches. Double-click M1 through M8 for the repeated motor channel. The populated design uses eight MCXA133 processors, eight DRV8300NRGER gate drivers, 48 Nexperia LFPAK56 MOSFETs, eight shunt amplifiers, eight SWD connectors, and two dedicated 5 V power converters. Each FET and driver solders directly to the four-layer PCB. Both Pololu converter modules are installed and wired during secondary assembly. The owner’s Pixhawk 4 and Pi 5 plug into dedicated harnesses.

**Quote one instrumented first article.** The files in `quote/` support engineering review and pricing. Electrical checks in CAD are complete. Installed output voltage, motor reversal, cable retention, thermal margins and the battery distribution assembly still require physical verification. An order designation for this revision means an engineering sample.

## What the assembler receives

| File | Use |
|---|---|
| fabrication_artwork.zip | Four copper layers, two mask, two paste, two silk, outline, Gerber job and separate plated/non-plated drill files |
| component_BOM.csv | 528 SMT placements, eight bottom-mounted radial capacitors and two factory-installed buck modules. Orientation of the eight SWD headers and six FETs per channel follows the board file. |
| smt_positions_mm.csv | Exactly the 528 SMT designators in the BOM, both sides, KiCad absolute coordinates, mm, bottom X unmirrored |
| wire_lands.csv | Pin, net, PCB face, machine XY and aircraft XY for every manual harness termination |
| star_bar.dxf | 1:1 mm machining contours for two tinned copper distribution bars, detailed in assembly.md |
| assembly.md | Factory wiring, manual-operation parts, cut allowances, power and programming instructions, and acceptance hold points |
| board-drc.json, erc.json | KiCad 10.0.5 verification reports |
| Omni8_engineering_RFQ.zip | The files above plus the native circuit/project, custom libraries and source attribution, staged together for a first-article quotation |

The board is 120 × 120 × 1.6 mm with four 3.2 mm NPTHs on a 108 mm square. In a KiCad top view, the aircraft’s forward axis points right and its left axis points up. Board centre is (100,100) mm. Isolate the high-side battery star and bolted shunt from the frame. Their installed location must follow the final pack, leads and structural support.

## Release checks

- KiCad found **zero DRC errors, unconnected items and schematic-parity differences**. The 74 warnings cover 40 footprint-library version differences, 26 silk features clipped by mask and eight text-stroke warnings. Confirm the driver and MCU land patterns, pin one, aperture and thermal-pad details with the assembler against the MPN drawings. Use the supplied manufacturing geometry during review.
- ERC found zero errors and three labels with a single endpoint. RX, P1_30 and P1_31 are retained MCU breakout net names. The routed project uses 0.10 mm track/space, 0.08 mm minimum via annuli and selective 0.16 mm through drills on low-current signals. Larger reference power vias retain 0.20 mm bores. Request a *four-layer advanced-process* DFM response with actual finished via and copper thickness. The minimum annulus is about 3.15 mil. Check drill registration at the chosen stackup. [PCBWay advanced capabilities](https://www.pcbway.com/advanced-pcb-capabilities.html)
- The source single ESC has a vendor rating of 25 A continuous. The eight-channel PCB has a different power feed, capacitor layout, substrate area and thermal environment. The assembled system’s continuous rating is open. At 16 A in each of eight channels, the propulsion branch alone draws 128 A. At a 12 V bus, 5 A for the Pi plus 3 A for the flight-controller rail would add about 3.9 A at an assumed 85% conversion efficiency. Size the battery, shunt, harness, disconnect and factory fixture for that study case pending measured duty cycles. [NXP reference design](https://www.nxp.com/design/design-center/development-boards-and-designs/MR-ESC-AM32)
- Use the eight PWM outputs on the owner’s Pixhawk 4 FMU connector. Bench-calibrate the voltage divider and current scale in PX4. Check the ADC pins while both avionics and propulsion loads change. Verify regulator voltage *at the equipment connector* and verify the pulse train during startup, arm, disarm, loss of offboard commands, RC kill and processor reset. A low pulse at one end of the signed throttle range can command full reverse. [Pixhawk 4 wiring](https://docs.px4.io/main/en/assembly/quick_start_pixhawk4)
- The supplier can quote the named Castle connector, MT60 motor mates, covered 80 A commissioning fuse, copper bars, R9DS cable and production-intent wire lengths. Repeatable delivery requires actual battery and receiver confirmation, fault protection and covered harness fit, final motor lead lengths, regulator screening, and a validated settings image. Final battery and harness selection depend on measured duty cycle and current. The ECO should include a physical sample for harness gauge, cap leads, switch heights and post clearance. An aircraft entering flight test requires the propulsion and control qualification in the aircraft design.

## Reference hardware and modifications

The motor channels and associated libraries derive from NXP’s MR-ESC-MCXA-AM32 hardware, commit `f58936e02cddcc2485b7081c1b3d49c61cb4df64`, copyright 2026 NXP, Apache-2.0 WITH SHL-2.1. See LICENSE. This independent derivative repeats and reannotates eight channels, isolates their supply rails at the PCB, clips the power planes, relocates the reservoir capacitors, changes the probe pads, ground connection and via lands, and adds the instrumentation, two converters and frame interfaces. The top- and bottom-side KiCad coordinate data and artwork come from this derivative. [Source design and firmware target](https://github.com/NXP-Robotics/MR-ESC-AM32/tree/f58936e02cddcc2485b7081c1b3d49c61cb4df64)
