from pathlib import Path
import cv2,numpy as np,csv
cv2.setNumThreads(1)
def extract():
 rows=[]; colors=[]; angles=[]
 for tag in ('154022','154640'):
  d=Path('captures/pair_20261220_'+tag)
  for i,row in enumerate(csv.DictReader((d/'pairs.csv').open())):
   assert int(row['index'])==i
   a,b=[cv2.imread(str(d/row[k])) for k in ['on','off']]
   assert a.shape==b.shape==(880,1164,3)
   # Use the unsaturated green peak where the blue halo is clipped.
   diff=cv2.subtract(a[448:],b[448:])
   f=cv2.transform(diff,np.array([[.18,.62,.20]],np.float32)).astype(np.float32)
   f=cv2.GaussianBlur(f,(3,3),.65)
   u=np.arange(1164)
   idx=np.clip(f.argmax(0)+np.arange(-17,18)[:,None],0,len(f)-1)
   v=f[idx,u]
   peak=v[17]
   bg=np.minimum(v[:4].mean(0),v[-4:].mean(0))
   contrast=peak-bg
   weights=np.maximum(v-(bg+.58*contrast),0)
   y=448+(idx*weights).sum(0)/np.maximum(.01,weights.sum(0))
   valid=(peak>16)&(contrast>10)&(y>450)&(y<877)
   colors.append(b[np.clip(y.round().astype(int),0,879),u,::-1])
   y[~valid]=np.nan
   rows.append(y); angles.append(float(row['pitch_deg']))
   if i%50==0:print(tag,i,valid.sum(),flush=True)
 assert len(rows)==344
 np.savez_compressed('paired344.npz',line=np.array(rows,dtype='f4'),rgb=np.array(colors),imu=np.array(angles))
if __name__=='__main__':extract()
