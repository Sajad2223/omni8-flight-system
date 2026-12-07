"""Synthetic camera-to-radio control checks. Run beside vision_hold.py with OpenCV and NumPy."""
import cv2
import numpy as np
from vision_hold import (BODY,DATUM,FACES,Hold,Operator,ARM,DISARM,DRIVE,angles_matrix,camera_params,
                         find_tags,pose,rotation_angle,tag_corners,track,validate_rig)
from protocol import make_reply

def synthetic():
    eye=np.array([.03,-.65,.80])
    nz=np.array([.06,.04,.06])-eye;nz/=np.linalg.norm(nz)
    nx=np.cross(nz,[0,0,1]);nx/=np.linalg.norm(nx)
    ny=np.cross(nz,nx)
    camera_r=np.vstack([nx,ny,nz]);camera_t=-camera_r@eye
    rig={'size':[1280,720],'K':[[1450,0,640],[0,1440,360],[0,0,1]],'D':[.005,-.01,.0003,-.0004,0],
         'intrinsics_rms_px':.22,'R_camera_world':camera_r,'t_camera_world_m':camera_t,
         'body_side_m':.065,'datum_side_m':.1,'tag_to_cg_body_m':[.01,-.005,-.024],'latency_upper_s':.035}
    validate_rig(rig);k,d=camera_params(rig)
    angle=[2.5,-3.,6.];body_r=angles_matrix(angle); body_t=np.array([.15,.07,.07])
    expected=body_t+body_r@np.asarray(rig['tag_to_cg_body_m'])
    pixels={};frame=np.full((720,1280),255,np.uint8)
    for ident,size,r_world,t_world in [(DATUM,.1,np.eye(3),np.zeros(3)),(BODY,.065,body_r,body_t)]:
        points=tag_corners(size)
        pts=cv2.projectPoints(points,cv2.Rodrigues(camera_r@r_world)[0],camera_r@t_world+camera_t,k,d)[0].reshape(4,2)
        pixels[ident]=pts
        pattern=cv2.aruco.generateImageMarker(FACES,ident,240)
        transform=cv2.getPerspectiveTransform(np.array([[0,0],[239,0],[239,239],[0,239]],np.float32),pts.astype(np.float32))
        warped=cv2.warpPerspective(pattern,transform,(1280,720),borderValue=255)
        frame=np.minimum(frame,warped)
    cg,r=track(pixels,rig)
    assert np.linalg.norm(cg-expected)<1e-6 and rotation_angle(r.T@body_r)<1e-4
    cg,r=track(find_tags(frame),rig)
    error=np.linalg.norm(cg-expected);tilt_err=rotation_angle(r.T@body_r)
    assert error<.003 and tilt_err<1.5,(error,tilt_err)
    print(f'Render/detect/PnP registration error {1000*error:.2f} mm, orientation error {tilt_err:.2f} deg.')
    for invalid in ({DATUM:pixels[DATUM]}, {BODY:pixels[BODY]}, {DATUM:pixels[DATUM]+[50,0],BODY:pixels[BODY]}):
        try:track(invalid,rig)
        except ValueError:pass
        else:raise AssertionError('accepted invalid visual geometry')
    front=np.array([[600,320],[680,320],[680,400],[600,400]],np.float64)
    try:pose(front,.065,k,np.zeros(5))
    except ValueError:pass
    else:raise AssertionError('accepted ambiguous face-on geometry')
    return cg,r,angle


def interlocks(cg,r,angle):
    hold=Hold()
    for n in range(32):hold.observe(n*.033,cg,r)
    assert hold.valid(1.05,101,0,1.0,angle)
    hold.capture(1.05,101);assert hold.valid(1.06,101,1,1.05,angle)
    assert hold.controls((2,-1,3))==(0,0,0,200,-100,300)
    hold.observe(1.05,cg+[.004,-.002,0],r)
    acc=hold.controls((2,-1,3));assert acc[0]<0 and acc[1]>0 and np.linalg.norm(acc[:3])<=80.9
    op=Operator();op.refresh((0,)*6,2)
    assert op.response((101,1,0),0,2)==(DISARM,(0,)*6)
    assert op.request(ARM,2.02)==ARM
    for idx in range(2,23):
        now=2+(idx-1)*.15
        op.refresh((0,)*6,now);op.response((101,idx,0),1,now)
    assert op.request(DRIVE,5.17)==DRIVE
    op.refresh(acc,5.18);reply=op.response((101,23,0),1,5.2)
    assert reply==(DRIVE,acc)
    frame=make_reply(19,bytes(range(16)),(101,23,0),reply[0],reply[1][:3],reply[1][3:])
    assert len(frame)==48
    assert not hold.valid(1.21,101,1,1.2,angle) and hold.target is None
    hold.observe(1.22,cg,r);assert hold.target is None
    for n in range(30):hold.observe(1.3+n*.033,cg,r)
    hold.capture(2.28,101)
    assert not hold.valid(2.29,102,0,2.28,angle) and hold.target is None
    assert op.response((102,1,0),0,5.25)==(DISARM,(0,)*6)
    for n in range(30):hold.observe(3+n*.033,cg,r)
    hold.capture(3.98,102)
    assert not hold.valid(3.99,102,1,3.98,(35,0,0)) and hold.target is None
    print('Passed stale-camera, missing/moved markers, pose ambiguity, orientation disagreement, reboot, reacquisition, deadman protocol and acceleration sign checks.')


def delayed_rig():
    """Sampled outer-loop example, including camera delay, radio period and actuator lag."""
    h=Hold();r=np.eye(3);pos=np.zeros(3);vel=np.zeros(3);acc=np.zeros(3);command=np.zeros(3)
    dt=.01; history=[];maximum=0.
    for i in range(1700):
        now=i*dt
        history.append(pos.copy())
        if i>=6 and i%3==0:h.observe((i-6)*dt,history[i-6],r)
        if i==90:h.capture(now,77)
        if i==105:vel[:]=[.08,-.055,.045]
        if h.target is not None:
            assert h.valid(now,77,1,now,(0,0,0))
            if i%15==0:command=np.asarray(h.controls((0,0,0))[:3])*.00980665
        acc+=(command-acc)*(1-np.exp(-dt/.18))
        pos+=vel*dt+.5*acc*dt**2;vel+=acc*dt
        maximum=max(maximum,np.linalg.norm(pos))
    print(f'Delayed model: peak displacement {1000*maximum:.1f} mm and final {1000*np.linalg.norm(pos):.1f} mm after the 3D velocity disturbance.')
    assert maximum<.12 and np.linalg.norm(pos)<.004

if __name__=='__main__':
    interlocks(*synthetic())
    delayed_rig()
