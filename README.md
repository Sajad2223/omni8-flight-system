# Omni8 Flight System

Source for an eight-rotor cubic aircraft research concept, including force allocation, geometry generation, ground software and embedded control. The standalone V2 integrates the flight computer, radio and reversible motor-control design; an earlier Pixhawk/Pi revision is retained separately.

## Getting started

Python 3; NumPy and SciPy for allocation and qualification calculations. Firmware, PCB and CAD workflows require the toolchains documented in their subfolders, including KiCad and Autodesk Fusion where applicable.

Run from the repository root:

```sh
python -m pip install -r control/requirements.txt
python sizing.py
```

## Project structure

`control/`, `mechanical/`, `electronics/` and `ground/` describe the original revision. `standalone_v2/` contains the newer design, firmware and qualification tools.

## Configuration

The original and standalone V2 designs have separate setup notes. Use the design briefs for geometry, mass and thrust assumptions, and replace example inputs with measurements when assessing a physical build.
