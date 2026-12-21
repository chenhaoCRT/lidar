"""Laser scan v1.0. No hardware access in this module."""
import argparse, csv, json
from pathlib import Path
import numpy as np
import cv2

BASE=Path(__file__).resolve().parent
C=json.loads((BASE/'calibration.json').read_text(encoding='utf8'))
W,H=C['preview_wh']
CX,CY=C['center_xy']
U=np.arange(W)-CX
S=C['slope_y_per_x']
K=C['distance_cm']*10*C['dy_down_px']
def limit(i):
    return json.loads((BASE/('motor_limit%d.json'%i)).read_text())['imu_rpy_deg'][1]
A,B=limit(1),limit(2)
# Uniform grid clipped inward. Never generate a target beyond a measured endpoint.
ANGLES=np.arange(int(np.floor(A*10)),int(np.ceil(B*10))-1,-1)/10.

def stripe(img):
    if img is None or img.shape!=(H,W,3):
        raise ValueError('Expected the full 1164x880 preview, BGR8')
    # Blue halo around the saturated core. Exclude uniform highlights.
    b,g,r=cv2.split(img[H//2:])
    weights=cv2.subtract(b,r)
    halo=cv2.dilate(weights,np.ones((55,1),np.uint8))
    mask=((r>180)&(b>210)&(halo>65)).astype(np.uint8)
    # choose the longest contiguous vertical run per column
    last=np.full(W,-1)
    best=np.zeros(W,int)
    y=np.full(W,np.nan)
    for i,row in enumerate(mask):
        last[row==0]=i
        n=i-last
        ok=(n>best)&(n>=2)&(n<=60)
        y[ok]=H//2+i-(n[ok]-1)/2
        best[ok]=n[ok]
    y[(best==0)|(y>=H-1)]=np.nan
    return y

def depth(y):
    dy=y-CY-S*U
    return np.divide(K,dy,out=np.full_like(dy,np.nan),where=dy>8)

def read(path):
    return cv2.imdecode(np.fromfile(str(path),dtype=np.uint8),cv2.IMREAD_COLOR)

def save(out,angles,ys,f,source):
    zero = -2.725021 if source == 'hardware' else -4.0
    out=Path(out)
    out.mkdir(parents=True,exist_ok=True)
    angles=np.asarray(angles,float)
    ys=np.asarray(ys,float)
    z=depth(ys)
    good=np.isfinite(z)&(z>0)&(z<65535)
    z[~good]=np.nan
    mm=np.rint(np.nan_to_num(z)).astype('<u2')
    np.savez_compressed(out/'profiles.npz',raw_pitch=angles,laser_y=ys,z_mm=z)
    lo,hi=np.percentile(z[good],[2,98]) if good.any() else (0,1)
    if hi-lo<50:
        lo,hi=lo-25,hi+25
    norm=np.clip((mm.astype(float)-lo)/(hi-lo),0,1)
    rgb=cv2.applyColorMap(np.uint8(255*(1-norm)),cv2.COLORMAP_TURBO)
    rgb[~good]=0
    if len(angles)==1:
        rgb=np.repeat(rgb,64,axis=0)
    for name,img in [('depth_mm.png',mm),('depth_color.png',rgb)]:
        cv2.imencode('.png',img)[1].tofile(str(out/name))
    # Y up, Z forward, rotation about optical centre assumed.
    i,j=np.where(good)
    d=z[i,j]
    t=np.deg2rad(zero-angles[i])
    v=(CY-ys[i,j])*d/f
    xyz=np.column_stack([U[j]*d/f,v*np.cos(t)+d*np.sin(t),d*np.cos(t)-v*np.sin(t)])
    with (out/'cloud.ply').open('wb') as fp:
        fp.write(('ply\nformat binary_little_endian 1.0\ncomment estimated mm '+source+
          '\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\nend_header\n'%len(i)).encode())
        xyz.astype('<f4').tofile(fp)
    info=dict(source=source,rows=len(angles),valid_rows=int(good.any(axis=1).sum()),points=len(i),
          median_mm=float(np.median(d)) if len(d) else None,color_range_mm=[lo,hi],
          focal_px_assumed=f,zero_pitch_deg=zero,step_deg=.1)
    (out/'summary.json').write_text(json.dumps(info,indent=2))
    print(info)

def replay(manifest):
    rows=np.full((len(ANGLES),W),np.nan)
    actual=ANGLES.copy()
    errors=np.full(len(rows),np.inf)
    with manifest.open(encoding='utf-8-sig') as fp:
        for record in csv.DictReader(fp):
            p=float(record['pitch_deg'])
            if not B<=p<=A: continue
            k=int(np.argmin(abs(ANGLES-p)))
            err=abs(ANGLES[k]-p)
            if err<=.050001 and err<errors[k]:
                line=stripe(read(manifest.parent/record['file']))
                if np.isfinite(line).any():
                    rows[k],actual[k],errors[k]=line,p,err
    return actual,rows

def synthetic():
    x=U[None,:]/W
    y=np.linspace(-.5,.5,len(ANGLES))[:,None]
    z=1800+300*x+200*y
    z=np.where((abs(x+.20)<.18)&(abs(y-.05)<.27),1130+170*x,z)
    ball=.17**2-(x-.19)**2-(y+.07)**2
    z=np.where(ball>0,1050-1200*np.sqrt(np.maximum(0,ball)),z)
    return z,np.round(CY+S*U+K/z,1)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=['wall','synthetic','csv'])
    p.add_argument('out',type=Path)
    p.add_argument('--manifest',type=Path)
    p.add_argument('--focal',type=float,default=W)
    a=p.parse_args()
    if not 0<a.focal<1e6: p.error('invalid focal length')
    if a.mode=='wall':
        angles,ys=[-4.0],[stripe(read(BASE/'wall95.png'))]
    elif a.mode=='synthetic':
        angles,ys=ANGLES,synthetic()[1]
    else:
        if not a.manifest: p.error('--manifest required')
        angles,ys=replay(a.manifest)
    save(a.out,angles,ys,a.focal,a.mode)

