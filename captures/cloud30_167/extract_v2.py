'''Offline paired-frame laser extraction. Input directory contains pairs.csv.'''
import argparse, csv
from pathlib import Path
import cv2 as cv
import numpy as np

cv.setNumThreads(1)
K = 3

def peaks(on, off):
    if on is None or off is None or on.shape != off.shape or on.shape != (880,1164,3):
        raise ValueError("Missing or mismatched 1164 x 880 BGR pair")
    h,w = on.shape[:2]
    u = np.arange(w)
    diff = cv.subtract(on,off)
    # Blue detects weak reflections. G/R gradients help centre a clipped blue plateau.
    b,g,r = cv.split(diff)
    s = cv.transform(diff, np.float32([[.55,.32,.13]])).astype(np.float32)
    s = cv.GaussianBlur(s,(5,5),.95)
    sample = s[::6]
    base = np.median(sample,axis=0)
    noise = np.maximum(1.,1.4826*np.median(abs(sample-base),axis=0))
    # Suppress broad glow. Find distinct maxima over the entire image.
    local = cv.blur(s,(1,39))
    score = s - local
    mx = cv.dilate(score,np.ones((15,1),np.uint8))
    score[(score<mx)|(s<base+4*noise)|(score<2.5*noise)] = 0
    out=[]
    for _ in range(K):
        j = score.argmax(axis=0)
        strength = score[j,u]
        idx = (j+np.arange(-14,15)[:,None]).clip(0,h-1)
        vals = s[idx,u]
        bg = np.minimum(vals[:3].mean(0),vals[-3:].mean(0))
        peak = s[j,u]
        prominence = peak-bg
        weights = np.maximum(vals-bg-.55*prominence,0)
        # Keep only the contiguous lobe containing the maximum.
        for k in range(1,15):
            for sign in (-1,1):
                a=14+sign*k
                weights[a,weights[a-sign]==0]=0
        y=(idx*weights).sum(0)/np.maximum(weights.sum(0),.001)
        v=np.rint(y).astype(int).clip(0,h-1)
        blue = b[idx,u].max(0).astype(float)
        valid=(strength>0)&(prominence>=4*noise)&(blue>=6)&(j>=2)&(j<h-2)&(abs(y-j)<9)
        confidence = np.where(valid, (strength+.25*peak)/noise, 0)
        out.append((np.where(valid,y,np.nan), confidence, off[v,u,::-1]))
        score[(j+np.arange(-20,21)[:,None]).clip(0,h-1),u]=0
    return tuple(np.stack(x) for x in zip(*out))

def green_core(a,b):
    diff=cv.subtract(a[448:],b[448:])
    f=cv.transform(diff,np.float32([[.18,.62,.20]])).astype(np.float32)
    f=cv.GaussianBlur(f,(3,3),.65)
    u=np.arange(1164)
    idx=np.clip(f.argmax(0)+np.arange(-17,18)[:,None],0,len(f)-1)
    v=f[idx,u]
    peak=v[17]
    bg=np.minimum(v[:4].mean(0),v[-4:].mean(0))
    w=np.maximum(v-(bg+.58*(peak-bg)),0)
    y=448+(idx*w).sum(0)/np.maximum(.01,w.sum(0))
    rgb=b[np.clip(y.round().astype(int),0,879),u,::-1]
    y[~((peak>16)&(peak-bg>10)&(y>450)&(y<877))]=np.nan
    return y,rgb

def collect(folder,dst):
    green=[]; greenrgb=[]
    lines=[]; conf=[]; rgb=[]; angles=[]
    with (folder/'pairs.csv').open(encoding='utf-8-sig') as fp:
        for i,row in enumerate(csv.DictReader(fp)):
            if int(row['index'])!=i: raise ValueError("Non-sequential frame IDs")
            a,b=[cv.imdecode(np.fromfile(folder/row[k],np.uint8),1) for k in ('on','off')]
            y,q,c=peaks(a,b)
            v,col=green_core(a,b)
            green.append(v);greenrgb.append(col)
            lines.append(y);conf.append(q);rgb.append(c);angles.append(float(row['pitch_deg']))
            if i%40==0: print(i,np.isfinite(y).sum(),flush=True)
    dst.mkdir(exist_ok=True,parents=True)
    np.savez_compressed(dst/'paired05.npz',line=green,rgb=greenrgb,imu=angles)
    np.savez_compressed(dst/'candidates.npz',y=np.array(lines,'f4'),q=np.array(conf,'f4'),
                        rgb=rgb,imu=angles)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    collect(args.folder,args.out)

