from pathlib import Path
import numpy as np, cv2, json, os
import sys
import csv
base=Path.cwd()
def progress(percent,label):
    path=base/'console/compute-progress.json'
    tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(dict(percent=percent,label=label)))
    tmp.replace(path)
progress(1,'读取数据')
params=json.loads(sys.argv[2])
src=Path(sys.argv[1])
out=src/'web_result'
out.mkdir(exist_ok=True)
if not (src/'paired918.npz').exists():
    a=np.load(src/'lines.npz')
    lines=a['line']
    rgb=np.zeros(lines.shape+(3,),np.uint8)
    cv2.setNumThreads(1)
    for i,row in enumerate(lines):
        if i%10==0: progress(2+int(63*i/len(lines)),'提取颜色')
        img=cv2.imread(str(src/('%04d_off.png'%i)))
        rgb[i]=img[np.nan_to_num(row).round().astype(int),np.arange(len(row)),::-1]
    np.savez(src/'paired918.npz',imu=a['imu'],line=lines,rgb=rgb)
os.chdir(out)
progress(66,'加载激光线')
c=json.loads((base/'console/calibration.json').read_text())
r=np.load("../paired918.npz")
y=r["line"].astype(float)
h,w=y.shape
assert h>0 and w==1164
f=params['focal']/(.0038*4)
B=params['baseline']
u=np.arange(w)-581.5
v95=c["laser_y_at_center_px"]+c["slope_y_per_x"]*u
vinf=v95+f*B/950
def median(a,rows,cols):
    p=np.pad(a,((rows//2,rows//2),(cols//2,cols//2)),mode='edge')
    return np.median(np.stack([p[i:i+len(a),j:j+a.shape[1]] for i in range(rows) for j in range(cols)]),0)
def estimate(v):
    denom=vinf-v
    return np.divide(f*B,denom,out=np.full_like(denom,np.nan),where=denom>8)
z=estimate(y)
assert np.allclose(estimate(v95),950) and np.all(estimate(v95-10)<950)
# A pixel is an outlier when it is far from the median of its surroundings. The rows of a coarse
# step lie far apart, so they are not compared across more than about half a degree.
rows=5 if params['step']<=.15 else 3 if params['step']<=.3 else 1
med=cv2.medianBlur(np.nan_to_num(y).astype('f4'),5) if rows==5 else median(np.nan_to_num(y).astype('f4'),rows,5)
ok=np.isfinite(z)&(abs(med-y)<3)&(z<65535)
pitch=r['imu']-496*180/32768
t=np.deg2rad(params['offset']-pitch)[:,None]
x=u*z/f
Y=B*np.cos(t)+(z+36)*np.sin(t)
Z=(z+36)*np.cos(t)-B*np.sin(t)
assert np.allclose((Y*np.cos(t)-Z*np.sin(t))[ok],B)
xyz=np.stack([x,Y,Z],axis=2)
progress(76,'写入完整点云')
def ply(name,mask):
    obj=np.empty(mask.sum(),dtype=[('pos','<f4',3),('rgb','u1',3)])
    obj['pos']=xyz[mask]
    obj['rgb']=r['rgb'][mask]
    header=('ply\nformat binary_little_endian 1.0\ncomment mm approximate laser above camera\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'%len(obj)).encode()
    Path(name).write_bytes(header+obj.tobytes())
    assert np.isfinite(obj['pos']).all() and len(Path(name).read_bytes())==len(header)+15*len(obj)
    print(name,len(obj))
ply('cloud.ply',ok)
progress(86,'写入近景点云')
ply('near.ply',ok&(z<=params['near']))
mm=np.where(ok,np.rint(z),0).astype('uint16')
progress(93,'生成深度图')
cv2.imwrite('depth_mm.png',mm)
assert np.array_equal(cv2.imread('depth_mm.png',-1),mm)
def colors(z):
    return cv2.applyColorMap(np.uint8(np.clip((1100-z)*255/850,0,255)),cv2.COLORMAP_TURBO)
im=colors(mm.astype(float))
im[~ok]=0
cv2.imwrite('depth.png',im[::-1])
canvas=np.full((h+76,w,3),24,np.uint8)
canvas[:h]=im[::-1]
canvas[h+21:h+37,82:1082]=colors(np.linspace(250,1100,1000)[None,:])
for k in [250,420,590,760,930,1100]:
    cv2.putText(canvas,str(k)+' mm',(int(82+(k-250)*999/850)-36,h+62),0,.51,(230,230,230),1,cv2.LINE_AA)
cv2.imwrite('preview.png',canvas)
print(f,vinf.mean(),np.percentile(z[ok],[1,50,99]),ok.any(1).sum())
np.savetxt('angles.csv',np.c_[np.arange(h),pitch,r['imu']],delimiter=',',header='index,legacy_pitch,imu_pitch',comments='',fmt=['%d','%.4f','%.4f'])
print('row0 left/right',*[np.nanmedian(z[0,s]) for s in (slice(0,450),slice(850,1150))])


Path('report.json').write_text(json.dumps(dict(rows=h,points=int(ok.sum()),settings=params)))
progress(100,'计算完成')
