import numpy as np,cv2
from extract_v2 import peaks,green_core
from select_peaks import select
a=np.zeros((880,1164,3),'u1')
assert not np.isfinite(peaks(a,a)[0]).any()
assert not np.isfinite(green_core(a,a)[0]).any()
b=a.copy()
b[225:230,:,0]=26
b[700:705,:,0]=120
b[540,432]=255
y,q,_=peaks(b,a)
valid,ix=select(np.stack([y]*5),np.stack([q]*5))
for v in (227,702):
 assert np.any((abs(y-v)<1)&valid[2],axis=0).mean()>.99
assert not ((abs(y-540)<1)&valid[2]).any()
old=np.load('paired05.npz')['line']
new=np.load('profiles_v2.npz')['line']
assert old.shape==new.shape==(209,1164)
assert np.array_equal(np.load('paired05.npz')['imu'],np.load('profiles_v2.npz')['imu'])
print('tests OK')

