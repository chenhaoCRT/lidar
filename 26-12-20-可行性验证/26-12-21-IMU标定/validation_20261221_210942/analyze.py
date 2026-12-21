import numpy as np
from pathlib import Path
from imu_static_pitch import corrected_pitch
p=Path(__file__).parent
a=np.loadtxt(p/'points.csv',delimiter=',',skiprows=1)
goal=[0,5,10,15,*range(10,-76,-5),*range(-70,16,5),10,5,0]
assert a.shape==(43,11) and np.array_equal(a[:,0],goal)
x=a[:,1]-a[0,1]
single=(a[:,3]-a[0,3])*360/16384
encoder=(single+360*np.round((x*50-single)/360))/50
print('encoder vs segmented motor max',max(abs(x-encoder)))
assert max(abs(x-encoder))<.04
x=encoder
raw=a[:,4]-a[0,4]
new=a[:,-1]
assert np.allclose(new,[corrected_pitch(r[5],r[7],a[0,5],a[0,7]) for r in a],rtol=0,atol=1e-8)
out=np.c_[a[:,0],x,raw,new,raw-x,new-x]
np.savetxt(p/'validation.csv',out,header='target_deg,motor_delta,imu_delta,corrected_delta,imu_error,corrected_error',comments='',fmt='%.6f',delimiter=',')
for name,idx in [('all',slice(1,None)),('out',slice(3,22)),('back',slice(22,40))]:
 for y in [raw,new]:
  e=(y-x)[idx]
  print(name,'mae/rms/max',np.mean(abs(e)),np.mean(e**2)**.5,max(abs(e)))
for y in [raw,new]:
 print('dir mean/max',np.mean(abs(y[4:21]-y[38:21:-1])),max(abs(y[4:21]-y[38:21:-1])))
print(out[[3,6,12,15,18,21,39,42]].round(4))

