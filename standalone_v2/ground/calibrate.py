"""Fit per-aircraft parameters from labelled IMU, ADC and dynamometer observations."""
import argparse
import csv
import itertools
import json
import math
import statistics
import time
import sys
from collections import defaultdict
from pathlib import Path

def records(path, names):
    with path.open(newline='') as stream:
        rows=csv.DictReader(stream)
        if not set(names)<=set(rows.fieldnames or []):
            raise ValueError(f'{path.name} requires {", ".join(names)}')
        return list(rows)

def number(row, name):
    x=float(row[name])
    if not math.isfinite(x): raise ValueError(f'Nonfinite {name}')
    return x

def imu_fit(path):
    keys=('ax_g','ay_g','az_g')
    samples=defaultdict(list)
    for row in records(path,('face',*keys)):
        samples[row['face']].append([number(row,k) for k in keys])
    faces=['+X','-X','+Y','-Y','+Z','-Z']
    if set(samples)!=set(faces) or min(map(len,samples.values()))<5:
        raise ValueError('Record at least five stationary samples in each of the six orientations')
    centres={k:list(map(statistics.median,zip(*v))) for k,v in samples.items()}
    for face,group in samples.items():
        if max(math.dist(s,centres[face]) for s in group)>.04:
            raise ValueError(f'Excess movement during {face} capture')
    response=[[(p-n)/2 for p,n in zip(centres[faces[2*j]],centres[faces[2*j+1]])] for j in range(3)]
    order=max(itertools.permutations(range(3)),key=lambda o:sum(abs(response[i][k]) for i,k in enumerate(o)))
    signs=[1 if response[i][k]>0 else -1 for i,k in enumerate(order)]
    inversions=sum(order[i]>order[j] for i in range(3) for j in range(i+1,3))
    if (-1)**inversions*math.prod(signs)!=1: raise ValueError('Mapped frames have different handedness; recheck the face labels')
    gains=[0.]*3; bias=[0.]*3
    for i,k in enumerate(order):
        span=abs(response[i][k])
        if not .84<=span<=1.18: raise ValueError('Unexpected accelerometer scale')
        gains[k]=1/span
        bias[k]=(centres[faces[2*i]][k]+centres[faces[2*i+1]][k])/2
    for j,face in enumerate(faces):
        fitted=[signs[i]*(centres[face][k]-bias[k])*gains[k] for i,k in enumerate(order)]
        expected=[0.]*3; expected[j//2]=1. if j%2==0 else -1.
        if math.dist(fitted,expected)>.05: raise ValueError(f'{face} cross-axis residual exceeds 0.05 g')
    return dict(axis_map=[s*(k+1) for s,k in zip(signs,order)],accel_gain=gains,accel_bias_g=bias)

def power_fit(path):
    fields=('v_counts','v_meter','i_counts','i_meter')
    data=[[number(row,k) for k in fields] for row in records(path,fields)]
    if len(data)<3: raise ValueError('At least three measured power operating points required')
    v,y,a,b=map(list,zip(*data))
    if min(v)<=0 or max(v)>=4095 or min(a)<0 or max(a)>=4095:
        raise ValueError('ADC count out of range or saturated')
    if max(y)-min(y)<2 or max(b)-min(b)<1 or min(abs(x) for x in b)>.1:
        raise ValueError('Include a zero-current point, at least 2 V of span and 1 A of load variation')
    kv=sum(x*z for x,z in zip(v,y))/sum(x*x for x in v)
    mean=statistics.mean(a); denom=sum((x-mean)**2 for x in a)
    if not denom: raise ValueError('Current-sense output is constant')
    ki=sum((x-mean)*(z-statistics.mean(b)) for x,z in zip(a,b))/denom
    if min(kv,ki)<=0: raise ValueError('Check measured polarities')
    zero=mean-statistics.mean(b)/ki
    if max(abs(kv*x-z) for x,z in zip(v,y))>.15 or max(abs(ki*(x-zero)-z) for x,z in zip(a,b))>max(.15,.03*(max(b)-min(b))):
        raise ValueError('ADC linear fit residual too large; review shunt, range and reference readings')
    return dict(adc_v_per_count=kv,adc_a_per_count=ki,adc_zero_current_count=zero)

def motors_fit(path):
    fields=('motor','knot','pwm_us','force_n','reaction_nm','bus_v')
    sets=defaultdict(list)
    voltages=[]
    for row in records(path,fields):
        i,k=int(row['motor']),int(row['knot'])
        if not (1<=i<=8 and -2<=k<=2): raise ValueError('Invalid motor or knot')
        vals=[number(row,x) for x in fields[2:]]
        sets[i,k].append(vals); voltages.append(vals[-1])
    if len(sets)!=40 or min(map(len,sets.values()))<2:
        raise ValueError('Provide at least two runs at each of five signed knots on each of eight motors')
    if not 10<=min(voltages)<=max(voltages)<=17 or max(voltages)-min(voltages)>.35:
        raise ValueError('Use the same qualified loaded pack-voltage bin (maximum span 0.35 V)')
    out=[]
    for i in range(1,9):
        fs=[]; pulses=[]; torque=[]
        for k in range(-2,3):
            rows=sets[i,k]
            pp,ff,qq,_=zip(*rows)
            if max(pp)-min(pp)>2 or max(ff)-min(ff)>max(.15,.10*abs(statistics.mean(ff))):
                raise ValueError(f'M{i} knot {k} is not repeatable')
            f=statistics.mean(ff)
            if k==0 and max(map(abs,ff))>.10: raise ValueError(f'M{i} neutral is spinning or fixture tare is wrong')
            if k*f<0 or (k and abs(f)<.15): raise ValueError('Force sign disagrees with knot')
            fs.append(f if k else 0.); pulses.append(statistics.mean(pp))
            torque.append(statistics.mean(qq)*(1 if i%2 else -1))
        if not all(a<b for a,b in zip(fs,fs[1:])): raise ValueError(f'M{i} forces must be increasing')
        if not (all(a<b for a,b in zip(pulses,pulses[1:])) or all(a>b for a,b in zip(pulses,pulses[1:]))):
            raise ValueError(f'M{i} PWM must be monotonic')
        if not 1450<=pulses[2]<=1550: raise ValueError(f'M{i} neutral pulse outside supported range')
        drag=sum(f*t for f,t in zip(fs,torque))/sum(f*f for f in fs)
        if not 0<drag<.1 or max(abs(t-drag*f) for t,f in zip(torque,fs))>max(.01,.15*max(map(abs,torque))):
            raise ValueError(f'M{i} reaction sign or drag asymmetry does not fit the firmware model')
        out.append(dict(force_n=fs,pwm_us=pulses,drag_m=drag))
    return out

def dynamics_fit(path):
    """Conservative rate and neutral dwell estimates from identified fixture intervals."""
    rows=records(path,('motor','sign','force_step_n','t10_s','t90_s','coast_ms'))
    grouped=defaultdict(list)
    for row in rows:
        m,sign=int(row['motor']),int(row['sign'])
        step,t10,t90,coast=(number(row,k) for k in ('force_step_n','t10_s','t90_s','coast_ms'))
        if not (1<=m<=8 and sign in (-1,1) and step>0 and 0<=t10<t90 and coast>0):
            raise ValueError('Invalid motor, polarity or transition measurement')
        grouped[m,sign].append((.8*step/(t90-t10),coast))
    if len(grouped)!=16 or min(map(len,grouped.values()))<2:
        raise ValueError('At least two qualified fixture transitions per polarity and motor are required')
    out=[]
    for m in range(1,9):
        events=grouped[m,-1]+grouped[m,1]
        rate=.75*min(r for r,_ in events)
        dwell=math.ceil(1.25*max(t for _,t in events))
        if not .05<=rate<=1000 or not 1<=dwell<=3000:
            raise ValueError('Measured dynamics outside the supported firmware envelope')
        out.append(dict(slew_n_s=rate,reverse_neutral_ms=dwell))
    return out

def capture_face(port, face, output, duration):
    """Collect one stationary face from the aircraft UART with the motor gate open."""
    import serial
    cols=('ms','accel_x_g','accel_y_g','accel_z_g','gyro_x_rad_s','gyro_y_rad_s','gyro_z_rad_s',
          'v_adc','i_adc','pressure_pa','state','flags')
    if not 1<=duration<=60: raise ValueError('Choose a capture between 1 and 60 s')
    rows=[]; start=time.monotonic()
    with serial.Serial(port,115200,timeout=.20) as uart:
        uart.reset_input_buffer()
        while time.monotonic()-start<duration:
            raw=uart.readline(300).decode('ascii',errors='ignore').strip().split(',')
            if len(raw)!=len(cols): continue
            try: vals=[float(v) for v in raw]
            except ValueError: continue
            if not all(math.isfinite(v) for v in (*vals[:9],*vals[10:])): continue
            # Accept only disarmed/cal-needed samples with fresh IMU and open local permit.
            state,flags=int(vals[-2]),int(vals[-1])
            if state not in (0,3) or not flags&1 or flags&8: continue
            if math.sqrt(sum(v*v for v in vals[4:7]))>.05: continue
            rows.append((face,*vals[1:4]))
    if len(rows)<5: raise ValueError('Too few stationary samples. Check the port, IMU, state and local enable.')
    output.parent.mkdir(parents=True,exist_ok=True)
    header=('face','ax_g','ay_g','az_g')
    if output.exists():
        previous=records(output,header)
        if any(row['face']==face for row in previous):
            raise ValueError('This face is already present. Start a fresh capture file for a repeat.')
    with output.open('a',newline='') as f:
        w=csv.writer(f)
        if f.tell()==0:w.writerow(header)
        w.writerows(rows)
    print(f'Captured {len(rows)} samples for {face}.')

def main():
    if len(sys.argv)>1 and sys.argv[1]=='capture':
        cc=argparse.ArgumentParser(description='Read one labelled stationary face over the 3.3 V USB/UART adapter.')
        cc.add_argument('--port',required=True)
        cc.add_argument('--face',required=True,choices=['+X','-X','+Y','-Y','+Z','-Z'])
        cc.add_argument('--output',type=Path,required=True)
        cc.add_argument('--seconds',type=float,default=3)
        cap=cc.parse_args(sys.argv[2:])
        try: capture_face(cap.port,cap.face,cap.output,cap.seconds)
        except (ImportError,OSError,ValueError) as exc: cc.error(str(exc))
        return
    c=argparse.ArgumentParser(description=__doc__)
    c.add_argument('template',type=Path)
    c.add_argument('output',type=Path)
    c.add_argument('--imu',required=True,type=Path)
    c.add_argument('--power',required=True,type=Path)
    c.add_argument('--motors',required=True,type=Path)
    c.add_argument('--dynamics',type=Path,help='Optional fixture step-response and coast intervals')
    a=c.parse_args()
    try:
        if a.template.resolve()==a.output.resolve(): raise ValueError('Choose a separate output path to preserve the input')
        config=json.loads(a.template.read_text()); config.update(imu_fit(a.imu));config.update(power_fit(a.power))
        fitted=motors_fit(a.motors)
        if len(config['motor'])!=8: raise ValueError('Template must define eight motors')
        for base,update in zip(config['motor'],fitted): base.update(update)
        if a.dynamics:
            for base,update in zip(config['motor'],dynamics_fit(a.dynamics)): base.update(update)
        a.output.parent.mkdir(exist_ok=True,parents=True)
        with a.output.open('x') as out: json.dump(config,out,indent=2,allow_nan=False);out.write('\n')
    except (OSError,ValueError,KeyError) as exc: c.error(str(exc))
    print('Fitted IMU, ADC and signed thrust/torque tables. Measure mass, CG and control limits before packing.')

if __name__=='__main__':
    main()
