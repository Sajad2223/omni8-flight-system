"""Laptop operator station for the Omni8 standalone controller."""
import argparse
from dataclasses import dataclass
import importlib.util
import json
import math
import queue
import threading
import time
from pathlib import Path

from protocol import ARM, DISARM, DRIVE, KILL, decode, encode, make_reply, pair_files, read_beacon, read_pair

@dataclass(frozen=True)
class Envelope:
    accel_mg: int = 150
    tilt_deg: float = 15
    yaw_deg: float = 90
    tracking_deg: float = 180

    @classmethod
    def load(cls, path):
        """Read the same completed schema used for the flash calibration."""
        cfg = json.loads(Path(path).read_text())
        module_path = Path(__file__).resolve().parents[1] / 'firmware' / 'configure.py'
        spec = importlib.util.spec_from_file_location('omni2_configure', module_path)
        schema = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(schema)
        schema.calibrate(cfg)  # All per-aircraft fields and motor curves must be present and finite.

        def limit(name, low, high):
            v = cfg[name]
            if type(v) not in (float, int) or not math.isfinite(v) or not low <= v <= high:
                raise ValueError(f'{name} must be between {low} and {high}')
            return v

        accel = limit('max_accel_g', .005, 1)
        tilt = limit('max_tilt_deg', 1, 180)
        tracking = limit('max_rotation_error_deg', 1, 180)
        yaw = limit('laptop_yaw_limit_deg', 1, 180) if 'laptop_yaw_limit_deg' in cfg else min(90, tracking)
        # The MCU multiplies integer millig by 0.001f before checking its float limit.
        return cls(math.ceil(1000 * accel) - 1, tilt, yaw, tracking)

    def acceleration(self, values):
        norm = math.hypot(*values)
        scale = self.accel_mg / norm if norm > self.accel_mg else 1
        return tuple(math.trunc(v * scale) for v in values)

def orientation(angles):
    """Body-to-world quaternion for roll, pitch, yaw in degrees (ZYX)."""
    r,p,y = (math.radians(x) / 2 for x in angles)
    cr,sr = math.cos(r),math.sin(r)
    cp,sp = math.cos(p),math.sin(p)
    cy,sy = math.cos(y),math.sin(y)
    return cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy

def pose_error(a, b):
    dot = abs(sum(x*y for x,y in zip(orientation(a),orientation(b))))
    return math.degrees(2 * math.acos(min(1, dot)))

def tilt(angles):
    return math.degrees(math.acos(max(-1, min(1, math.cos(math.radians(angles[0])) *
                                                 math.cos(math.radians(angles[1]))))))

class ManualCommands:
    """Limit combined requests and advance a continuous attitude reference during a hold."""
    def __init__(self, envelope):
        self.limit = envelope
        self.reference = None
        self.previous = 0.

    def reset(self):
        self.reference = None

    def step(self, requested, measured, now):
        angles = requested[3:]
        if max(tilt(angles), tilt(measured)) > self.limit.tilt_deg + .00001:
            raise ValueError('Reduce combined roll/pitch to the tilt limit')
        if abs(angles[2]) > self.limit.yaw_deg + .00001:
            raise ValueError('Reduce yaw to the station limit')
        # A distant endpoint cannot initiate a flip, even with a 180° calibrated tilt.
        if pose_error(angles, measured) > min(30., self.limit.tracking_deg) + .00001:
            raise ValueError('Bring attitude sliders closer to measured attitude')
        if self.reference is None:
            self.reference = tuple(measured)
            self.previous = now
        delta = tuple((v-r+180) % 360-180 for v,r in zip(angles,self.reference))
        distance = sum(abs(x) for x in delta)
        budget = 15 * min(.08, max(0., now-self.previous))  # degrees per second across all axes
        fraction = min(1, budget/distance) if distance else 1
        next_angles = tuple((r+fraction*d+180) % 360-180 for r,d in zip(self.reference,delta))
        cd = tuple(round(x*100) for x in next_angles)
        transmitted = tuple(x/100 for x in cd)
        if (abs(transmitted[2]) > self.limit.yaw_deg + .00001 or
                tilt(transmitted) > self.limit.tilt_deg + .00001 or
                pose_error(transmitted, measured) > self.limit.tracking_deg + .00001):
            raise ValueError('Intermediate attitude exceeds the calibrated envelope')
        self.reference, self.previous = next_angles, now
        return (*self.limit.acceleration(requested[:3]), *cd)

class DriveGesture:
    """Only the input that began a hold owns it. Pair X11 auto-repeat release/press events."""
    def __init__(self, start, stop, idle, cancel):
        self.start, self.stop, self.defer, self.cancel = start, stop, idle, cancel
        self.owner = None
        self.space_down = False
        self.pending = None
        self.release_stamp = None

    def press(self, source, stamp=None):
        if source == 'space':
            if self.pending is not None:
                self.cancel(self.pending)
                self.pending = None
                if stamp == self.release_stamp:
                    return
                self.finish_space()
            if self.space_down:
                return
            self.space_down = True
        if self.owner is None and self.start():
            self.owner = source

    def release(self, source, stamp=None):
        if source == 'space':
            if self.space_down and self.pending is None:
                self.release_stamp = stamp
                self.pending = self.defer(self.finish_space)
        elif self.owner == source:
            self.owner = None
            self.stop()

    def finish_space(self):
        self.pending = None
        self.space_down = False
        if self.owner == 'space':
            self.owner = None
            self.stop()

    def clear(self):
        # A held Space must be physically released before it can acquire a new hold.
        self.owner = None

class Operator:
    """A UI lease and the aircraft boot token prevent stale commands after a pause."""
    def __init__(self):
        self.lock=threading.Lock()
        self.action=DISARM
        self.values=(0,)*6
        self.refreshed=0.
        self.last_seen=0.
        self.boot=None
        self.seq=0
        self.ready=False
        self.air_state=None
        self.armed_seen=None

    def request(self, action, now, values=None):
        with self.lock:
            if self.action==KILL and action in (ARM,DRIVE):
                return KILL
            if action in (ARM,DRIVE) and (not self.ready or now-self.last_seen>.35 or now-self.refreshed>.18):
                self.action=DISARM
            elif action==DRIVE and (self.action not in (ARM,DRIVE) or self.armed_seen is None or now-self.armed_seen<2.70):
                return self.action
            else:
                if action==DRIVE and values is not None:
                    self.values=tuple(values)
                    self.refreshed=now
                self.action=action
                if action==KILL: self.ready=False
            return self.action

    def refresh(self, values, now):
        with self.lock:
            if now-self.refreshed>.18 and self.action in (ARM,DRIVE):
                self.action=DISARM
            self.values=tuple(values)
            self.refreshed=now
            return self.action

    def response(self, challenge, state, now):
        with self.lock:
            boot,seq,_=challenge
            if self.boot!=boot or now-self.last_seen>.35:
                if self.action!=KILL: self.action=DISARM
                self.ready=False
                self.seq=0
                self.boot=boot
                self.armed_seen=None
            if seq<=self.seq: return None
            self.seq=seq
            self.last_seen=now
            self.air_state=state
            if state!=1: self.armed_seen=None
            elif self.armed_seen is None: self.armed_seen=now
            if self.action in (ARM,DRIVE) and (now-self.refreshed>.18 or (state!=1 and self.action==DRIVE)):
                self.action=DISARM
            if self.action==DISARM:
                self.ready=(state==0)
            if state in (2,3):
                self.ready=False
                if self.action!=KILL: self.action=DISARM
            values=self.values if self.action==DRIVE else (0,)*6
            return self.action,values

def radio_worker(port, credentials, operator, events, stop):
    import serial
    pair,key=credentials
    try:
        with serial.Serial(port,115200,timeout=.02,write_timeout=.06) as usb:
            usb.reset_input_buffer()
            buffer=bytearray(); overflow=False
            while not stop.is_set():
                for byte in usb.read(min(512,max(1,usb.in_waiting))):
                    if byte:
                        if len(buffer)<49: buffer.append(byte)
                        else: overflow=True
                        continue
                    try:
                        if overflow: continue
                        challenge,data=read_beacon(decode(buffer),pair,key)
                        answer=operator.response(challenge,data[0],time.monotonic())
                        if answer is None: continue
                        action,values=answer
                        frame=make_reply(pair,key,challenge,action,values[:3],values[3:])
                        usb.write(encode(frame))
                        events.put(('telemetry',(time.monotonic(),data,action)))
                    except ValueError:
                        pass
                    finally:
                        buffer.clear(); overflow=False
    except (OSError,serial.SerialException) as exc:
        events.put(('error',str(exc)))

def run_station(port,credentials,envelope=None):
    import tkinter as tk
    from tkinter import ttk
    envelope=envelope or Envelope()
    trajectory=ManualCommands(envelope)
    root=tk.Tk()
    root.title('Omni8 · operator station')
    root.minsize(620,420)
    panel=ttk.Frame(root,padding=18); panel.pack(expand=True,fill='both')
    ttk.Label(panel,text='Omni8 operator station',font=('TkDefaultFont',19,'bold')).grid(row=0,column=0,columnspan=3,sticky='w')
    status=tk.StringVar(value='Waiting for an authenticated vehicle beacon')
    ttk.Label(panel,textvariable=status,wraplength=650).grid(row=1,column=0,columnspan=3,sticky='w',pady=(4,14))
    values=[]
    slider_limits=(envelope.accel_mg,)*3 + (math.floor(envelope.tilt_deg), min(90,math.floor(envelope.tilt_deg)), math.floor(envelope.yaw_deg))
    for i,label in enumerate(('Forward accel (mg)','Left accel (mg)','Up accel (mg)','Roll (deg)','Pitch (deg)','Yaw (deg)')):
        limit=slider_limits[i]
        ttk.Label(panel,text=label).grid(row=i+2,column=0,sticky='w')
        value=tk.IntVar(value=0); values.append(value)
        scale=tk.Scale(panel,from_=-limit,to=limit,orient='horizontal',variable=value,length=320,resolution=1)
        scale.grid(row=i+2,column=1,columnspan=2,sticky='ew')
    operator=Operator(); events=queue.SimpleQueue(); stop=threading.Event()
    last=0.; last_msg=None; link_error=None
    notice=tk.StringVar(value='')
    outgoing=tk.StringVar(value='')
    def current():
        with operator.lock: return operator.action
    def end_hold():
        gesture.clear()
        trajectory.reset()
        if current()!=KILL: operator.request(DISARM,time.monotonic())
    def arm():
        if last_msg and last_msg[0]==0 and time.monotonic()-last<.35 and current()==DISARM:
            notice.set('')
            operator.request(ARM,time.monotonic())
    def drive():
        now=time.monotonic()
        if not last_msg or now-last>.35 or last_msg[0]!=1: return False
        if current() not in (ARM,DRIVE): return False
        # Set the reference and action atomically before the radio thread can answer a beacon.
        try: command=trajectory.step([v.get() for v in values], tuple(v/100 for v in last_msg[4:7]), now)
        except ValueError as exc:
            notice.set(str(exc)); end_hold(); return False
        if operator.request(DRIVE,now,command)==DRIVE: return True
        trajectory.reset()
        return False
    def reset():
        for value in values: value.set(0)
        gesture.clear(); trajectory.reset(); notice.set('')
        operator.request(DISARM,time.monotonic())
    def kill(event=None):
        operator.request(KILL,time.monotonic())
        gesture.clear(); trajectory.reset(); notice.set('Stop latched · use Disarm / zero to reset')
    gesture=DriveGesture(drive,end_hold,lambda cb:root.after(20,cb),root.after_cancel)
    buttons=ttk.Frame(panel); buttons.grid(row=8,column=0,columnspan=3,sticky='ew',pady=10)
    ttk.Button(buttons,text='Arm at neutral',command=arm).pack(side='left')
    hold=ttk.Button(buttons,text='Hold to apply commands')
    hold.state(["disabled"])
    hold.pack(side='left',padx=5)
    hold.bind('<ButtonPress-1>',lambda e: gesture.press('mouse'))
    hold.bind('<Leave>',lambda e: gesture.release('mouse'))
    root.bind_all('<ButtonRelease-1>',lambda e: gesture.release('mouse'))
    ttk.Button(buttons,text='Stop',command=kill).pack(side='left',padx=5)
    ttk.Button(buttons,text='Disarm / zero',command=reset).pack(side='left')
    ttk.Label(panel,text='Hold Space while moving the sliders, or hold the Apply button. Release to disarm. Escape stops the captive rig.',wraplength=610).grid(row=9,column=0,columnspan=3,sticky='w')
    ttk.Label(panel,textvariable=notice,wraplength=610).grid(row=10,column=0,columnspan=3,sticky='w')
    ttk.Label(panel,textvariable=outgoing,wraplength=610).grid(row=11,column=0,columnspan=3,sticky='w')
    # A dedicated first bindtag consumes Space before ttk can invoke a focused Arm or Stop button.
    def key(pressed,event):
        (gesture.press if pressed else gesture.release)('space',event.time)
        return 'break'
    def tag_widgets(widget):
        widget.bindtags(('OmniDriveKeys', *widget.bindtags()))
        for child in widget.winfo_children(): tag_widgets(child)
    tag_widgets(root)
    root.bind_class('OmniDriveKeys','<KeyPress-space>',lambda e:key(True,e))
    root.bind_class('OmniDriveKeys','<KeyRelease-space>',lambda e:key(False,e))
    def check_focus(event):
        def check():
            if root.focus_displayof() is None: end_hold()
        root.after_idle(check)
    root.bind('<FocusOut>',check_focus)
    root.bind('<Escape>',kill)
    def tick():
        nonlocal last,last_msg,link_error
        while not events.empty():
            kind,msg=events.get()
            if kind=='error': link_error=msg
            else: last,last_msg,_=msg
        now=time.monotonic()
        if link_error or not last or now-last>.35:
            end_hold()
            status.set('USB link closed · '+link_error if link_error else 'No recent authenticated telemetry · disarmed')
        else:
            state,flags,mv,ca,roll,pitch,yaw,alt=last_msg
            label={0:'Disarmed',1:'Armed',2:'Fault latched',3:'Calibration required'}.get(state,'Unknown')
            status.set(f'{label}    {mv/1000:.2f} V    {ca/100:.2f} A    roll {roll/100:.1f}°    pitch {pitch/100:.1f}°    yaw {yaw/100:.1f}°    flags 0x{flags:02x}')
        vals=(0,)*6
        if current()==DRIVE and gesture.owner is not None:
            try:
                vals=trajectory.step([v.get() for v in values],tuple(v/100 for v in last_msg[4:7]),now)
            except ValueError as exc:
                notice.set(str(exc)); end_hold()
        else:
            gesture.clear(); trajectory.reset()
        action=operator.refresh(vals,now)
        outgoing.set((f'Request  {vals[0]}, {vals[1]}, {vals[2]} mg    '
                      f'{vals[3]/100:.1f}°, {vals[4]/100:.1f}°, {vals[5]/100:.1f}°') if action==DRIVE else '')
        with operator.lock:
            can_drive=(operator.armed_seen is not None and now-operator.armed_seen>=2.70
                       and action in (ARM,DRIVE))
        hold.state(['!disabled'] if can_drive else ['disabled'])
        root.after(40,tick)
    def close():
        end_hold(); stop.set(); root.destroy()
    thread=threading.Thread(target=radio_worker,args=(port,credentials,operator,events,stop),daemon=True)
    thread.start(); root.protocol('WM_DELETE_WINDOW',close); tick(); root.mainloop(); thread.join(timeout=.3)

def main():
    cmd=argparse.ArgumentParser(description=__doc__)
    actions=cmd.add_subparsers(dest='operation',required=True)
    pair=actions.add_parser('pair',help='Create new private files for a single aircraft')
    pair.add_argument('directory',type=Path)
    station=actions.add_parser('station',help='Open laptop controls using a Feather M0 LoRa USB bridge')
    station.add_argument('--port',help='Serial path or COM port; autodetects one Feather M0 when omitted')
    station.add_argument('--pair',type=Path,default=Path(__file__).resolve().parents[1]/'private/aircraft-01/pair.json')
    station.add_argument('--envelope',type=Path,help='Completed per-aircraft calibration JSON for a qualified captive rig')
    args=cmd.parse_args()
    if args.operation=='pair':
        pair_files(args.directory)
        print('Created pair.json and pair_config.h in the new private directory.')
    else:
        try:
            import serial
        except ImportError:
            cmd.error('Install pyserial first with python3 -m pip install pyserial==3.5')
        from serial.tools import list_ports
        port=args.port
        if not port:
            found=[p.device for p in list_ports.comports() if (p.vid,p.pid)==(0x239a,0x800b)]
            if len(found)!=1: cmd.error('Connect one programmed Feather M0 or select its serial port with --port')
            port=found[0]
        try: creds=read_pair(args.pair)
        except (OSError,ValueError,KeyError) as err: cmd.error(f'Cannot open aircraft credentials: {err}')
        try: envelope=Envelope.load(args.envelope) if args.envelope else Envelope()
        except (OSError, ValueError, KeyError, TypeError, OverflowError, AttributeError) as err:
            cmd.error(f'Invalid aircraft calibration envelope: {err}')
        run_station(port,creds,envelope)

if __name__=='__main__':
    main()
