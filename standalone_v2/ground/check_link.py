"""Cross-check laptop messages against the compiled aircraft C implementation, without radios."""
import argparse
import ctypes as C
import os
import json
import random
import subprocess
import tempfile
from pathlib import Path

from main import DriveGesture, Envelope, ManualCommands, Operator, pose_error
from protocol import ARM, DISARM, DRIVE, KILL, decode, encode, make_reply, read_beacon, siphash

ROOT=Path(__file__).resolve().parents[1]
class Command(C.Structure):
    _fields_=[('action',C.c_uint8),('acc',C.c_int16*3),('att',C.c_int16*3)]
class Status(C.Structure):
    _fields_=[('state',C.c_uint8),('flags',C.c_uint8),('mv',C.c_uint16),
              ('ca',C.c_int16),('angles',C.c_int16*3),('alt',C.c_int16)]
class Link(C.Structure):
    _fields_=[('key',C.c_uint8*16),('pair',C.c_uint32),('seq',C.c_uint32),
              ('when',C.c_uint32),('boot',C.c_uint64),('open',C.c_bool)]

def check(lib):
    u8p=C.POINTER(C.c_uint8)
    lib.link_tag.argtypes=[u8p,u8p,C.c_uint];lib.link_tag.restype=C.c_uint64
    lib.link_beacon.argtypes=[C.POINTER(Link),C.c_uint32,C.POINTER(Status),u8p]
    lib.link_accept.argtypes=[C.POINTER(Link),C.c_uint32,u8p,C.POINTER(Command)]
    lib.link_accept.restype=C.c_bool
    def buf(x): return (C.c_uint8*len(x)).from_buffer_copy(x)
    k=bytes(range(16)); key=buf(k); rand=random.Random(98721)
    vectors=['310e0edd47db6f72','fd67dc93c539f874','5a4fa9d909806c0d','2d7efbd796666785']
    for length in range(128):
        data=bytes(range(length))
        tag=siphash(k,data)
        assert tag==lib.link_tag(key,buf(data),len(data)).to_bytes(8,'little')
        if length<len(vectors): assert tag.hex()==vectors[length]
    link=Link(key,123,0,0,42,False);st=Status(1,0x85,15950,-35,(C.c_int16*3)(-158,76,-3),-20)
    rx=(C.c_uint8*48)(); command=Command()
    def beacon(now):
        lib.link_beacon(C.byref(link),now,C.byref(st),rx)
        header,status=read_beacon(bytes(rx),123,k)
        assert status==(1,0x85,15950,-35,-158,76,-3,-20)
        return header
    def accepted(p,t):
        return lib.link_accept(C.byref(link),t,buf(p),C.byref(command))
    hdr=beacon(100); reply=make_reply(123,k,hdr,DRIVE,(-8,2,30),(205,15,-13))
    assert not accepted(reply[:39]+bytes([reply[39]^1])+reply[40:],110)
    assert accepted(reply,200) and list(command.acc)==[-8,2,30] and list(command.att)==[205,15,-13]
    assert not accepted(reply,201)
    hdr=beacon(300);stop=make_reply(123,k,hdr,KILL)
    assert not accepted(stop,436)
    hdr=beacon(450); assert not accepted(stop,460)
    assert not accepted(make_reply(123,k,(77,*hdr[1:]),ARM),460)
    hdr=beacon(0xfffffff0)
    assert accepted(make_reply(123,k,hdr,DISARM),5)
    for _ in range(1000):
        d=bytes(rand.randrange(256) for _ in range(48))
        assert decode(encode(d)[:-1])==d
    assert decode(encode(bytes(48))[:-1])==bytes(48)
    op=Operator();op.refresh((0,)*6,1.)
    assert op.response((1,1,0),0,1.)[0]==DISARM
    assert op.request(ARM,1.01)==ARM
    op.refresh((0,)*6,1.03)
    assert op.response((1,2,50),1,1.05)[0]==ARM
    assert op.request(DRIVE,1.15)==ARM
    for tick in range(19):
        now=1.15+.15*tick
        op.refresh((0,)*6,now);op.response((1,3+tick,0),1,now)
    assert op.request(DRIVE,3.87)==DRIVE
    assert op.response((2,1,0),0,3.88)[0]==DISARM
    op.refresh((0,)*6,3.90)
    assert op.response((2,2,0),0,4.00)[0]==DISARM
    op.request(ARM,4.01)
    assert op.refresh((0,)*6,4.45)==DISARM
    print('Passed C/Python MAC vectors, signed command and telemetry, late/reused responses, timer wrap, 1000 USB frames and operator deadman/reboot checks.')

def manual_checks(work):
    """Exercise the same gesture callbacks, operator and reference shaping as Tk."""
    queued = {}
    clock = [1.]
    def later(fn):
        queued[1] = fn
        return 1
    def flush():
        if queued: queued.pop(1)()
    op = Operator()
    def start():
        return op.request(DRIVE, clock[0], (1,2,3,400,500,600)) == DRIVE
    def stop():
        if op.action != KILL: op.request(DISARM, clock[0])
    hold = DriveGesture(start, stop, later, queued.pop)
    boot,seq = 1,0
    def beacon(state, gap=.1):
        nonlocal seq
        clock[0] += gap
        seq += 1
        op.refresh(op.values, clock[0])
        return op.response((boot,seq,0),state,clock[0])
    def arm_at_neutral():
        assert beacon(0)[0] == DISARM
        assert op.request(ARM,clock[0]) == ARM
        assert beacon(1)[0] == ARM
    def dwell():
        for _ in range(28): assert beacon(1)[0] == ARM

    arm_at_neutral()
    hold.press('space',101)
    assert hold.owner is None
    dwell()
    hold.press('space',102)  # Chord already down at arm dwell expiry must be released first.
    assert hold.owner is None
    hold.release('space',103); flush()
    hold.press('space',104)
    assert hold.owner == 'space' and beacon(1) == (DRIVE,(1,2,3,400,500,600))
    op.refresh((150,-10,20,30,40,50),clock[0])
    hold.release('mouse')  # Slider release, mouse leave or clicking Apply never steals Space.
    hold.press('mouse'); hold.release('mouse')
    assert beacon(1) == (DRIVE,(150,-10,20,30,40,50))
    for stamp in (201,202,203):
        hold.release('space',stamp); hold.press('space',stamp); flush()
        assert hold.owner=='space' and beacon(1)[0]==DRIVE
    hold.release('space',204); hold.press('space',209)  # a true quick release/press cannot rearm
    assert hold.owner is None and beacon(1)[0] == DISARM
    hold.release('space',210); flush()

    arm_at_neutral(); dwell()
    hold.press('mouse'); hold.press('space',230); hold.release('space',231); flush()
    assert hold.owner=='mouse' and beacon(1)[0]==DRIVE
    hold.release('mouse')
    assert beacon(1)[0]==DISARM

    arm_at_neutral(); dwell(); hold.press('space',300)
    stop(); hold.clear()  # Window focus loss.
    assert beacon(1)[0]==DISARM
    hold.press('space',301)
    assert hold.owner is None
    hold.release('space',302); flush()
    arm_at_neutral(); dwell(); hold.press('space',310)
    assert beacon(1,gap=.4)[0] == DISARM  # USB/link gap and stale UI independently expire.
    boot+=1; seq=0
    assert beacon(0)[0]==DISARM
    hold.clear()
    hold.press('space',311)
    assert hold.owner is None
    op.request(KILL,clock[0])
    hold.release('space',312); flush()
    assert beacon(2,gap=.4)[0] == KILL
    assert op.request(ARM,clock[0]) == KILL
    boot+=1; seq=0
    assert beacon(0)[0] == KILL
    op.request(DISARM,clock[0])
    assert beacon(0)[0] == DISARM

    cfg = dict(mass_kg=2.5, cg_m=[0]*3, axis_map=[1,2,3], accel_bias_g=[0]*3, accel_gain=[1]*3,
               attitude_gain=[4]*3, rate_gain=[.1]*3, max_torque_nm=[1]*3, max_accel_g=.5,
               max_tilt_deg=180, max_rotation_error_deg=45, adc_v_per_count=.009, adc_a_per_count=.07,
               adc_zero_current_count=0, min_v=12, max_v=16.8, max_a=45, laptop_yaw_limit_deg=100,
               motor=[dict(drag_m=.015,force_n=[-9,-4,0,5,13],pwm_us=[1080,1290,1500,1740,1940],
                           slew_n_s=10,reverse_neutral_ms=100)]*8)
    path=work/'synthetic.json'
    path.write_text(json.dumps(cfg))
    env=Envelope.load(path)
    assert env.accel_mg==499 and env.tilt_deg==180 and env.yaw_deg==100 and env.tracking_deg==45
    cmd = ManualCommands(env)
    assert cmd.step((499,-499,499,0,0,0),(0,0,0),0) == (288,-288,288,0,0,0)
    for values,current,limits in [((0,0,0,180,0,0),(0,0,0),env), ((0,0,0,15,15,0),(0,0,0),Envelope()),
                                  ((0,0,0,0,0,101),(0,0,95),env),
                                  ((0,0,0,0,0,11),(0,0,0),Envelope(tracking_deg=10))]:
        try: ManualCommands(limits).step(values,current,1.)
        except ValueError: pass
        else: raise AssertionError('Invalid pose accepted')
    prev=(0,0,0)
    for i in range(1,501):
        desired=min(179, i*.6)
        out=cmd.step((0,0,0,desired,0,0),prev,i*.04)
        angles=tuple(v/100 for v in out[3:])
        assert pose_error(prev,angles) <= .601
        prev=angles
    assert prev==(179,0,0)
    cfg.pop('laptop_yaw_limit_deg')
    path.write_text(json.dumps(cfg))
    assert Envelope.load(path).yaw_deg == 45
    for item,value in [('max_accel_g',2),('max_tilt_deg',181),('laptop_yaw_limit_deg',float('nan')),
                       ('motor',[]),('mass_kg',None)]:
        path.write_text(json.dumps({**cfg,item:value}))
        try: Envelope.load(path)
        except (ValueError,TypeError): pass
        else: raise AssertionError(f'Invalid profile {item} accepted')
    print('Passed keyboard/mouse ownership, key repeat, 2.7 s dwell, slider edits, focus/link/reboot/KILL and additional envelope/attitude slew checks.')

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--work',type=Path,required=True,help='Temporary directory inside the project')
    work=ap.parse_args().work
    work.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=work) as td:
        lib=Path(td)/'link_test.so'
        subprocess.run([os.getenv('CC','cc'),'-std=c11','-Wall','-Wextra','-Werror','-shared','-fPIC',
                        str(ROOT/'firmware/link.c'),'-o',str(lib)],check=True)
        check(C.CDLL(str(lib.resolve())))
        manual_checks(Path(td))

if __name__=='__main__':
    main()
