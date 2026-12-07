"""Single-point fixed-camera outer loop for the tethered Omni8 V2 commissioning rig."""
import argparse
import json
import math
import queue
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from main import Operator, radio_worker
from protocol import ARM, DISARM, DRIVE, KILL, read_pair

BODY, DATUM = 23, 7
MAX_AGE = 0.14
MAX_ERROR_M = 0.12
MAX_SPEED_M_S = 0.45
MAX_FORCE_MG = 80
CHECKER = (9, 6)
FACES = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
PARAMS = cv2.aruco.DetectorParameters()
PARAMS.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
DETECTOR = cv2.aruco.ArucoDetector(FACES, PARAMS)


def tag_corners(side):
    """Object axes are +X printed right, +Y printed up, +Z out of the ink."""
    h=side/2
    return np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]], dtype=np.float64)


def rotation_angle(r):
    return math.degrees(math.acos(np.clip((np.trace(r)-1)/2,-1,1)))


def angles_matrix(deg):
    a,b,c=np.deg2rad(deg)
    roll=cv2.Rodrigues(np.array([a,0.,0.]))[0]
    pitch=cv2.Rodrigues(np.array([0.,b,0.]))[0]
    yaw=cv2.Rodrigues(np.array([0.,0.,c]))[0]
    return yaw@pitch@roll


def pose(image_points, side, k, dist):
    """Resolve one oblique planar tag, rejecting ambiguous IPPE solutions."""
    pix=np.asarray(image_points,np.float64).reshape(4,2)
    if (not np.isfinite(pix).all()
            or min(np.linalg.norm(pix-np.roll(pix,1,axis=0),axis=1))<40
            or not cv2.isContourConvex(pix.astype(np.float32))):
        raise ValueError('Tag too small or degenerate')
    obj=tag_corners(side)
    count,rot,trans,_=cv2.solvePnPGeneric(obj,pix,k,dist,flags=cv2.SOLVEPNP_IPPE_SQUARE)
    candidates=[]
    for rv,tv in zip(rot[:count],trans[:count]):
        r=cv2.Rodrigues(rv)[0]; t=tv.reshape(3)
        # All physical corners must be in front, with the inked face toward the lens.
        if np.min((obj@r.T+t)[:,2])<=0 or np.dot(r[:,2],t)>=0: continue
        reproj=cv2.projectPoints(obj,rv,tv,k,dist)[0].reshape(4,2)
        error=np.sqrt(np.mean(np.sum((reproj-pix)**2,axis=1)))
        if math.isfinite(error): candidates.append((error,r,t))
    candidates.sort(key=lambda item:item[0])
    if not candidates or candidates[0][0]>1.2:
        raise ValueError('Tag reprojection error exceeds 1.2 px')
    if len(candidates)>1 and candidates[1][0]-candidates[0][0]<0.35:
        raise ValueError('Planar pose ambiguous; move the camera to an oblique angle')
    return candidates[0][1:]


def find_tags(frame):
    corners,ids,_=DETECTOR.detectMarkers(frame)
    found={}
    for pts,tag in zip(corners, [] if ids is None else ids.reshape(-1)):
        tag=int(tag)
        if tag in found: raise ValueError('Duplicate marker ID')
        found[tag]=pts.reshape(4,2)
    return found


def rectify_rotation(mean):
    u,_,v=np.linalg.svd(mean)
    return u@np.diag([1,1,np.linalg.det(u@v)])@v


def camera(cfg, index):
    cap=cv2.VideoCapture(index)
    if not cap.isOpened(): raise RuntimeError('Could not open camera')
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,cfg['size'][0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT,cfg['size'][1])
    cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
    return cap


def read_frame(cap, size):
    t=time.monotonic()
    ok,img=cap.read()
    if not ok or img is None: raise ValueError('Camera frame missing')
    if [img.shape[1],img.shape[0]]!=size: raise ValueError('Resolution differs from calibration')
    return t,img


def camera_params(cfg):
    k=np.asarray(cfg['K'],np.float64);d=np.asarray(cfg['D'],np.float64)
    if (k.shape!=(3,3) or d.size not in (4,5,8,12,14) or not np.isfinite(k).all()
            or not np.isfinite(d).all() or min(k[0,0],k[1,1])<=0
            or not 0<=cfg['intrinsics_rms_px']<=.75 or len(cfg['size'])!=2
            or min(cfg['size'])<100):
        raise ValueError('Invalid camera intrinsics')
    return k,d


def validate_rig(cfg):
    camera_params(cfg)
    r=np.asarray(cfg['R_camera_world'],float); t=np.asarray(cfg['t_camera_world_m'],float)
    off=np.asarray(cfg['tag_to_cg_body_m'],float)
    if (r.shape!=(3,3) or t.shape!=(3,) or off.shape!=(3,) or not np.isfinite(t).all()
            or not np.isfinite(off).all() or np.linalg.norm(off)>.35
            or not np.allclose(r.T@r,np.eye(3),atol=1e-5) or abs(np.linalg.det(r)-1)>1e-5
            or not .001<=cfg['latency_upper_s']<=.08 or not .03<=cfg['body_side_m']<=.10
            or not .05<=cfg['datum_side_m']<=.20):
        raise ValueError('Check rig extrinsic, CG offset, marker dimensions and 1–80 ms measured camera latency bound')


def track(tags,cfg):
    k,d=camera_params(cfg)
    if DATUM not in tags or BODY not in tags: raise ValueError('Both fixed datum and body tag must be visible')
    base_r=np.asarray(cfg['R_camera_world']); base_t=np.asarray(cfg['t_camera_world_m'])
    live_r,live_t=pose(tags[DATUM],cfg['datum_side_m'],k,d)
    if np.linalg.norm(live_t-base_t)>.012 or rotation_angle(base_r.T@live_r)>2.5:
        raise ValueError('Datum or camera moved from calibration')
    body_r,body_t=pose(tags[BODY],cfg['body_side_m'],k,d)
    r_wb=base_r.T@body_r
    cg=base_r.T@(body_t-base_t)+r_wb@np.asarray(cfg['tag_to_cg_body_m'])
    if np.max(np.abs(cg))>3: raise ValueError('Pose outside local rig workspace')
    return cg,r_wb


class Hold:
    """A target exists only after deliberate capture during this aircraft boot."""
    def __init__(self):
        self.last=None
        self.started=None
        self.target=None
        self.boot=None
        self.active_observed=False
        self.vel=np.zeros(3)
        self.reason='Waiting for both markers'

    def lose(self, reason):
        self.last=self.started=self.target=self.boot=None
        self.active_observed=False
        self.vel=np.zeros(3);self.reason=reason

    def observe(self, stamp, cg, rot):
        cg=np.asarray(cg)
        if not np.isfinite(cg).all(): self.lose('Invalid observation');return
        if self.last is not None:
            dt=stamp-self.last[0]
            if dt<=0 or dt>MAX_AGE or np.linalg.norm(cg-self.last[1])>.045:
                self.lose('Camera timing or position discontinuity')
            else:
                measured=(cg-self.last[1])/dt
                self.vel+= (1-math.exp(-dt/.12))*(measured-self.vel)
        if self.started is None: self.started=stamp
        self.last=(stamp,cg,rot)

    def valid(self,now,boot,state,seen,angles):
        if self.last is None: return False
        reason=None
        if not 0<=now-self.last[0]<=MAX_AGE: reason='Camera observation expired'
        elif boot is None or now-seen>.35 or state not in (0,1): reason='Aircraft telemetry unavailable or in fault'
        elif self.boot is not None and self.boot!=boot: reason='Aircraft rebooted'
        elif self.target is not None and state!=1 and self.active_observed: reason='Aircraft left armed state'
        elif np.linalg.norm(self.vel)>MAX_SPEED_M_S: reason='Measured speed exceeds rig envelope'
        elif rotation_angle(angles_matrix(angles).T@self.last[2])>10: reason='Camera and onboard attitude frames disagree'
        elif self.last[2][2,2]<math.cos(math.radians(10)): reason='Body tilt exceeds rig envelope'
        elif self.target is not None and np.linalg.norm(self.target-self.last[1])>MAX_ERROR_M: reason='Position error exceeds rig envelope'
        if reason:
            self.lose(reason);return False
        if state==1 and self.target is not None: self.active_observed=True
        return True

    def capture(self,now,boot):
        if (self.last is None or self.started is None or now-self.last[0]>MAX_AGE
                or self.last[0]-self.started<.65 or np.linalg.norm(self.vel)>.035 or boot is None):
            raise ValueError('Hold the rig still with both tags visible for at least 0.65 s')
        self.target=self.last[1].copy();self.boot=boot;self.active_observed=False
        self.reason='Fixed target captured'

    def controls(self,angles):
        if self.target is None or self.last is None: raise ValueError('No current captured target')
        a=2.0*(self.target-self.last[1])-1.25*self.vel
        scale=min(1,(MAX_FORCE_MG*9.80665/1000)/max(np.linalg.norm(a),1e-10))
        milli=np.rint((1000/9.80665)*scale*a).astype(int)
        return (*map(int,milli),*(round(100*v) for v in angles))


def collect_checker(args):
    cfg={'size':[args.width,args.height]};cap=camera(cfg,args.camera)
    args.folder.mkdir(exist_ok=True,parents=True)
    try:
        while True:
            _,img=read_frame(cap,cfg['size']);gray=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
            ok,corners=cv2.findChessboardCornersSB(gray,CHECKER)
            display=img.copy()
            if ok: cv2.drawChessboardCorners(display,CHECKER,corners,ok)
            cv2.imshow('Checkerboard - S saves a complete board, Q exits',display)
            k=cv2.waitKey(1)&255
            if k in (ord('q'),27): break
            if k==ord('s') and ok:
                dest=args.folder/f'checker-{time.time_ns()}.png'
                if not cv2.imwrite(str(dest),img): raise IOError(f'Cannot write {dest}')
                print(dest)
    finally: cap.release();cv2.destroyAllWindows()


def intrinsics(args):
    files=sorted(args.folder.glob('*.png'))
    world=np.zeros((CHECKER[0]*CHECKER[1],3),np.float32)
    world[:,:2]=np.mgrid[0:CHECKER[0],0:CHECKER[1]].T.reshape(-1,2)*(args.square_mm/1000)
    obj=[];pix=[];size=None
    for p in files:
        img=cv2.imread(str(p),cv2.IMREAD_GRAYSCALE)
        if img is None: continue
        dims=[img.shape[1],img.shape[0]]
        if size is not None and dims!=size: raise ValueError('Mixed image resolutions')
        size=dims;ok,pts=cv2.findChessboardCornersSB(img,CHECKER)
        if ok: obj.append(world);pix.append(pts)
    if not 1<=args.square_mm<=100: raise ValueError('Verify checker square dimensions in mm')
    if len(obj)<12: raise ValueError('Need 12 or more complete, varied checkerboard views')
    centred=np.array([np.mean(v,axis=0).ravel() for v in pix])
    if np.any(np.ptp(centred,axis=0)<np.array(size)*.28): raise ValueError('Cover more of both image axes')
    rms,k,d,rv,tv=cv2.calibrateCamera(obj,pix,tuple(size),None,None)
    residual=[]
    for target,pts,r,t in zip(obj,pix,rv,tv):
        predicted=cv2.projectPoints(target,r,t,k,d)[0]
        residual.append(float(np.sqrt(np.mean(np.sum((predicted-pts)**2,axis=2)))))
    if rms>.75 or max(residual)>1.15:raise ValueError(f'Camera fit RMS {rms:.2f}, worst {max(residual):.2f} px; repeat photos')
    cfg={'size':size,'K':k.tolist(),'D':d.ravel().tolist(),'intrinsics_rms_px':float(rms)}
    camera_params(cfg);args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(cfg,indent=2)+'\n')
    print(f'Fit {len(obj)} views. RMS {rms:.3f} px, worst {max(residual):.3f} px.')


def latency(args):
    """Measure an optical upper bound: first presentation request to camera receipt."""
    cfg=json.loads(args.intrinsics.read_text());camera_params(cfg);cap=camera(cfg,args.camera)
    codebook=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
    detector=cv2.aruco.ArucoDetector(codebook,PARAMS)
    issued={};observed={};start=time.monotonic();latest=-1.;key=0
    try:
        while time.monotonic()-start<18 and key<950:
            now=time.monotonic()
            if now-latest>=.045:
                image=np.full((420,420),255,np.uint8)
                image[48:372,48:372]=cv2.aruco.generateImageMarker(codebook,key,324)
                # Record before display submission so display pipeline latency is included.
                issued[key]=time.monotonic()
                cv2.imshow('Optical latency | camera sees this screen',image)
                latest=now;key+=1
            if cv2.waitKey(1)&255 in (27,ord('q')):break
            _,img=read_frame(cap,cfg['size']);received=time.monotonic()
            _,ids,_=detector.detectMarkers(img)
            for ident in ([] if ids is None else ids.ravel()):
                if int(ident) in issued:
                    # Last frame displaying each code gives a conservative pipeline bound.
                    observed[int(ident)]=max(observed.get(int(ident),0),received-issued[int(ident)])
    finally:cap.release();cv2.destroyAllWindows()
    if len(observed)<80:raise ValueError('Too few decoded display changes; repeat at the operational focus and resolution')
    worst=max(observed.values())*1000
    bound=math.ceil(worst+10)
    print(f'Optical check: {len(observed)} distinct display changes, largest measured bound {worst:.1f} ms; with 10 ms test margin {bound} ms.')
    if bound>80:raise ValueError('Measured pipeline exceeds the hold budget; improve camera, display timing or backend')
    print(f'Supply --latency-ms {bound} to register after repeating under normal laptop load.')

def register(args):
    cfg=json.loads(args.intrinsics.read_text());k,d=camera_params(cfg);cap=camera(cfg,args.camera)
    poses=[];start=time.monotonic()
    try:
        while len(poses)<40 and time.monotonic()-start<20:
            _,img=read_frame(cap,cfg['size']);tags=find_tags(img)
            if DATUM in tags:
                try: poses.append(pose(tags[DATUM],args.datum_mm/1000,k,d))
                except ValueError: pass
    finally: cap.release()
    if len(poses)!=40: raise ValueError('Need 40 clear stationary oblique observations of datum ID 7 in 20 s')
    r=rectify_rotation(np.mean([p[0] for p in poses],axis=0));t=np.median([p[1] for p in poses],axis=0)
    if max(rotation_angle(a.T@r) for a,_ in poses)>1.5 or max(np.linalg.norm(b-t) for _,b in poses)>.006:
        raise ValueError('Camera or datum registration unstable; improve focus and geometry')
    cfg.update(R_camera_world=r.tolist(),t_camera_world_m=t.tolist(),datum_side_m=args.datum_mm/1000,
               body_side_m=args.body_mm/1000,tag_to_cg_body_m=(np.array(args.tag_to_cg_mm)/1000).tolist(),
               latency_upper_s=args.latency_ms/1000)
    validate_rig(cfg)
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(cfg,indent=2)+'\n')
    print(f'Registered camera in datum frame, centre {(-r.T@t).round(3)} m')


def preview(args):
    cfg=json.loads(args.rig.read_text());validate_rig(cfg);cap=camera(cfg,args.camera)
    try:
        while True:
            _,img=read_frame(cap,cfg['size'])
            try:
                tags=find_tags(img)
                for ident,pts in tags.items():
                    cv2.polylines(img,[np.int32(pts)],True,(25,215,235),2)
                    cv2.putText(img,str(ident),tuple(pts[0].astype(int)),0,.6,(20,220,240),2)
                cg,r=track(tags,cfg)
                msg=f'CG in world (m) {cg.round(3)} tilt {math.degrees(math.acos(np.clip(r[2,2],-1,1))):.1f} deg'
            except ValueError as error:msg=str(error)
            cv2.putText(img,msg,(15,32),0,.58,(40,205,245),2)
            cv2.imshow('Vision-only preview | Q exits',img)
            if cv2.waitKey(1)&255 in (ord('q'),27):break
    finally:cap.release();cv2.destroyAllWindows()


def observation_worker(cfg,index,events,stop):
    cap=None
    try:
        cap=camera(cfg,index);previous=None
        while not stop.is_set():
            stamp,img=read_frame(cap,cfg['size'])
            gray=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
            # An exactly repeated grayscale raster is never a fresh measurement.
            if previous is not None and np.array_equal(previous,gray):
                events.put(('lost','Repeated camera frame'));continue
            previous=gray
            try:
                cg,r=track(find_tags(gray),cfg)
                events.put(('pose',(stamp-cfg['latency_upper_s'],cg,r)))
            except ValueError as e:events.put(('lost',str(e)))
    except (ValueError,OSError,RuntimeError,cv2.error) as e:events.put(('lost',str(e)))
    finally:
        if cap is not None:cap.release()


def station(args):
    import tkinter as tk
    from tkinter import ttk
    cfg=json.loads(args.rig.read_text());validate_rig(cfg)
    op=Operator();hold=Hold();events=queue.SimpleQueue();stop=threading.Event()
    root=tk.Tk();root.title('Omni8 · captive point hold');panel=ttk.Frame(root,padding=18);panel.pack(fill='both')
    message=tk.StringVar(value='Waiting for a camera observation and authenticated beacon')
    ttk.Label(panel,text='Captive point hold',font=('TkDefaultFont',18,'bold')).pack(anchor='w')
    ttk.Label(panel,textvariable=message,wraplength=580).pack(anchor='w',pady=9)
    controls=[]
    for label,lim in (('Roll',4),('Pitch',4),('Yaw',8)):
        v=tk.DoubleVar(value=0);controls.append(v)
        tk.Scale(panel,label=label+' (deg)',from_=-lim,to=lim,resolution=.5,orient='horizontal',variable=v,length=340).pack(anchor='w')
    last=0.;data=None;pressed=False;boot=None
    def clear(reason,action=DISARM):
        nonlocal pressed
        pressed=False;hold.lose(reason)
        with op.lock: now_action=op.action
        if action==KILL or now_action!=KILL:op.request(action,time.monotonic())
    def usable(now):
        with op.lock: token=op.boot
        if data is None: return False
        if data[1] & 0xd5 != 0xd5:
            hold.lose('Required IMU, power, radio, calibration or attitude flag missing');return False
        return hold.valid(now,token,data[0],last,np.asarray(data[4:7])*.01)
    def capture():
        nonlocal pressed
        now=time.monotonic()
        if data is None or data[0]!=0 or not usable(now):return
        with op.lock: token=op.boot
        try:hold.capture(now,token);pressed=False;op.request(DISARM,now)
        except ValueError as e:hold.reason=str(e)
    def arm():
        now=time.monotonic()
        if data is not None and data[0]==0 and hold.target is not None and usable(now):op.request(ARM,now)
    def press(_):
        nonlocal pressed
        now=time.monotonic()
        if hold.target is not None and usable(now) and data[0]==1:
            pressed=op.request(DRIVE,now)==DRIVE
    def release(_=None):
        if pressed:clear('Deadman released; capture again')
    def focus(_):
        if root.focus_displayof() is None:clear('Window focus lost; capture again')
    buttons=ttk.Frame(panel);buttons.pack(anchor='w',pady=9)
    ttk.Button(buttons,text='Capture current point',command=capture).pack(side='left')
    ttk.Button(buttons,text='Arm at neutral',command=arm).pack(side='left',padx=3)
    drive=ttk.Button(buttons,text='Hold fixed point');drive.pack(side='left')
    drive.bind('<ButtonPress-1>',press);drive.bind('<Leave>',release);root.bind_all('<ButtonRelease-1>',release)
    ttk.Button(buttons,text='Stop',command=lambda:clear('Stop latched',KILL)).pack(side='left',padx=3)
    ttk.Button(panel,text='Disarm / reset',command=lambda:(op.request(DISARM,time.monotonic()),clear('Disarmed; capture again'))).pack(anchor='w')
    root.bind('<Escape>',lambda _:clear('Stop latched',KILL));root.bind('<FocusOut>',lambda _:root.after_idle(lambda:focus(None)))
    def tick():
        nonlocal last,data,boot
        now=time.monotonic()
        while not events.empty():
            what,value=events.get()
            if what=='pose':hold.observe(*value)
            elif what in ('lost','error'):clear(str(value))
            elif what=='telemetry':
                last,data,echo=value
                with op.lock: token=op.boot
                if boot is not None and boot!=token:clear('Aircraft rebooted; capture again')
                boot=token
                if pressed and echo!=DRIVE:clear('Aircraft or UI lease ended')
        ok=usable(now)
        if not ok and (hold.target is not None or pressed):clear(hold.reason)
        if hold.target is None:
            with op.lock: active=op.action in (ARM,DRIVE)
            if active:clear(hold.reason)
        cmd=(0,)*6
        if hold.target is not None and ok:
            cmd=hold.controls([v.get() for v in controls])
        op.refresh(cmd,now)
        with op.lock:
            action=op.action
            ready=op.air_state==1 and op.armed_seen is not None and now-op.armed_seen>=2.70
        drive.state(['!disabled'] if hold.target is not None and ok and ready else ['disabled'])
        target='none' if hold.target is None else np.array2string(hold.target,precision=3)
        pos='unavailable' if hold.last is None else np.array2string(hold.last[1],precision=3)
        state='waiting' if data is None else ('disarmed','armed','fault','calibration needed')[min(3,data[0])]
        message.set(f'{hold.reason}   |   {state}   |   action {action}\nCG {pos} m    target {target} m')
        root.after(25,tick)
    def close():clear('Closing');stop.set();root.destroy()
    root.protocol('WM_DELETE_WINDOW',close)
    t1=threading.Thread(target=radio_worker,args=(args.port,read_pair(args.pair),op,events,stop),daemon=True)
    t2=threading.Thread(target=observation_worker,args=(cfg,args.camera,events,stop),daemon=True)
    t1.start();t2.start();tick();root.mainloop();stop.set()


def markers(folder):
    """Write actual-size SVG templates with white borders around both dictionary tags."""
    folder.mkdir(parents=True,exist_ok=True)
    def paper():
        return ['<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="279mm" viewBox="0 0 210 279">','<rect width="210" height="279" fill="white"/>']
    out=paper()
    for ident,side,x,y,name in ((DATUM,100,55,23,'Fixed datum 7'),(BODY,65,72,165,'Body 23')):
        pixels=cv2.aruco.generateImageMarker(FACES,ident,6)
        for i in range(6):
            for j in range(6):
                if pixels[i,j]==0:out.append(f'<rect x="{x+j*side/6:.5f}" y="{y+i*side/6:.5f}" width="{side/6+.001:.5f}" height="{side/6+.001:.5f}"/>')
        out.append(f'<text x="105" y="{y+side+12}" text-anchor="middle" font-family="sans-serif" font-size="3.6">{name} | black edge {side} mm | +X right, +Y up</text>')
    out.append('</svg>');(folder/'vision_markers.svg').write_text('\n'.join(out)+'\n')
    out=paper()
    for i in range(7):
        for j in range(10):
            if (i+j)%2==0:out.append(f'<rect x="{5+20*j}" y="{60+20*i}" width="20" height="20"/>')
    out.append('<text x="105" y="224" text-anchor="middle" font-family="sans-serif" font-size="4">9 x 6 internal corners | nominal 20 mm squares | print at 100%</text></svg>')
    (folder/'vision_checkerboard.svg').write_text('\n'.join(out)+'\n')


def main():
    ap=argparse.ArgumentParser(description=__doc__);actions=ap.add_subparsers(dest='mode',required=True)
    g=actions.add_parser('templates');g.add_argument('folder',type=Path)
    c=actions.add_parser('collect');c.add_argument('folder',type=Path);c.add_argument('--camera',type=int,default=0);c.add_argument('--width',type=int,default=1280);c.add_argument('--height',type=int,default=720)
    intr=actions.add_parser('intrinsics');intr.add_argument('folder',type=Path);intr.add_argument('output',type=Path);intr.add_argument('--square-mm',type=float,default=20)
    lat=actions.add_parser('latency');lat.add_argument('intrinsics',type=Path);lat.add_argument('--camera',type=int,default=0)
    reg=actions.add_parser('register');reg.add_argument('intrinsics',type=Path);reg.add_argument('output',type=Path);reg.add_argument('--camera',type=int,default=0);reg.add_argument('--datum-mm',type=float,default=100);reg.add_argument('--body-mm',type=float,default=65);reg.add_argument('--tag-to-cg-mm',nargs=3,required=True,type=float);reg.add_argument('--latency-ms',type=float,required=True)
    pr=actions.add_parser('preview');pr.add_argument('--rig',type=Path,required=True);pr.add_argument('--camera',type=int,default=0)
    run=actions.add_parser('station');run.add_argument('--rig',type=Path,required=True);run.add_argument('--camera',type=int,default=0);run.add_argument('--pair',type=Path,required=True);run.add_argument('--port',required=True)
    args=ap.parse_args()
    if args.mode=='templates':markers(args.folder)
    elif args.mode=='collect':collect_checker(args)
    elif args.mode=='intrinsics':intrinsics(args)
    elif args.mode=='latency':latency(args)
    elif args.mode=='register':register(args)
    elif args.mode=='preview':preview(args)
    else:station(args)


if __name__=='__main__':
    main()
