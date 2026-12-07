"""Generate geometry constants or a per-aircraft calibration blob for SWD provisioning."""
import argparse
import json
import math
import struct
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIELDS = dict(mass_kg=1, cg_m=3, axis_map=3, accel_bias_g=3, accel_gain=3,
              attitude_gain=3, rate_gain=3, max_torque_nm=3, max_accel_g=1, max_tilt_deg=1,
              max_rotation_error_deg=1, adc_v_per_count=1, adc_a_per_count=1,
              adc_zero_current_count=1, min_v=1, max_v=1, max_a=1)

def geometry():
    """Emit SI lever arms and spin signs for the actual mechanical motor order."""
    rotors = json.loads((ROOT/'mechanical'/'geometry.json').read_text())['rotors']
    if [r['motor'] for r in rotors] != list(range(1, 9)):
        raise ValueError('Expected consecutive M1 through M8')
    rows = []
    for r in rotors:
        axes = r['axis_flu']
        if abs(sum(x*x for x in axes) - 1) > 1e-6 or r['positive_spin'] not in ('CW', 'CCW'):
            raise ValueError(f"Invalid axis or spin at M{r['motor']}")
        values = [x/1000 for x in r['center_mm']] + axes + [1 if r['positive_spin']=='CW' else -1]
        rows.append('    {'+', '.join(f'{v:.10f}f' for v in values)+'},')
    return '/* Generated from mechanical/geometry.json by configure.py. */\nstatic const float rotor[8][7] = {\n'+'\n'.join(rows)+'\n};\n'

def calibrate(cfg):
    vals=[]
    for name, n in FIELDS.items():
        v = [cfg[name]] if n == 1 else cfg[name]
        if len(v)!=n:
            raise ValueError(f'{name} requires {n} values')
        vals.extend(v)
    if len(cfg['motor'])!=8:
        raise ValueError('Eight motor calibrations required')
    for m in cfg['motor']:
        if len(m['force_n'])!=5 or len(m['pwm_us'])!=5:
            raise ValueError('Five signed force/pulse knots required on each motor')
        vals.extend([m['drag_m'], *m['force_n'], *m['pwm_us'], m['slew_n_s'], m['reverse_neutral_ms']])
    if any(type(x) not in (int,float) or not math.isfinite(x) for x in vals):
        raise ValueError('Complete all measurements and gains with finite numbers')
    data=struct.pack('<II'+'f'*len(vals),0x3243564f,1,*vals)
    return data + struct.pack('<I',zlib.crc32(data))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='mode',required=True)
    for mode in ('geometry','template','pack'):
        cmd=sub.add_parser(mode)
        if mode=='pack': cmd.add_argument('input',type=Path)
        cmd.add_argument('output',type=Path)
    opts=parser.parse_args()
    opts.output.parent.mkdir(parents=True,exist_ok=True)
    if opts.mode=='geometry':
        opts.output.write_text(geometry())
    elif opts.mode=='template':
        cfg={k:None if n==1 else [None]*n for k,n in FIELDS.items()}
        cfg['motor']=[{'drag_m':None,'force_n':[None,None,0,None,None],'pwm_us':[None]*5,'slew_n_s':None,'reverse_neutral_ms':None} for _ in range(8)]
        opts.output.write_text(json.dumps(cfg,indent=2)+'\n')
    else:
        opts.output.write_bytes(calibrate(json.loads(opts.input.read_text())))

if __name__=='__main__':
    main()
