import numpy as np,cv2,json
from pathlib import Path
import os,sys
os.chdir(Path(__file__).resolve().parent)
p=Path('.')
offset=np.array([float(q) for q in sys.argv[1:]] or [0,0,36])
assert offset.shape==(3,)
dx,dy_up,dz=offset
r=np.load(p/'paired344.npz')
C=json.loads((p/'calibration.json').read_text())
y=r['line']
h,w=y.shape
u=np.arange(w)-581.5
pitch=r['imu'][0]-np.arange(h)*.1
theta=np.deg2rad(-4-pitch)
dy=y-439.5-C['slope_y_per_x']*u
z=np.divide(950*C['dy_down_px'],dy,out=np.full_like(dy,np.nan),where=dy>8)
med=cv2.medianBlur(np.nan_to_num(y),5)
keep=np.isfinite(z)&(abs(med-y)<3)&(z<65535)
np.savetxt(p/'angles.csv',np.c_[np.arange(h),pitch,r['imu']],fmt=['%d','%.5f','%.5f'],header='row,motor_pitch,imu_pitch',delimiter=',',comments='')
cv2.imwrite(str(p/'depth_mm.png'),np.where(keep,z,0).round().astype('uint16'))
low,high=np.percentile(z[keep],[2,98])
im=cv2.applyColorMap(np.uint8(255*np.clip(np.log(high/np.nan_to_num(z,nan=high))/np.log(high/low),0,1)),cv2.COLORMAP_TURBO)
im[~keep]=0
cv2.imwrite(str(p/'depth.png'),im)
def write(name,mask):
 i,j=np.where(mask)
 t=theta[i]; d=z[i,j]; v=(439.5-y[i,j])*d/1164+dy_up; forward=d+dz
 pts=np.empty(len(i),dtype=[('xyz','<f4',3),('rgb','u1',3)])
 pts['xyz']=np.c_[u[j]*d/1164+dx,v*np.cos(t)+forward*np.sin(t),forward*np.cos(t)-v*np.sin(t)]
 pts['rgb']=r['rgb'][i,j]
 head=('ply\nformat binary_little_endian 1.0\ncomment approximate mm\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'%len(i)).encode()
 with (p/name).open('wb') as fp:
  fp.write(head)
  pts.tofile(fp)
 assert (p/name).stat().st_size==len(head)+15*len(i) and np.isfinite(pts['xyz']).all()
 print(name,len(i))
write('scan344.ply',keep)
write('near_2m.ply',keep&(z<=2000))
print(low,high,np.median(z[keep]),keep.any(1).sum())
assert cv2.imread(str(p/'depth_mm.png'),-1).astype(bool).sum()==keep.sum()

