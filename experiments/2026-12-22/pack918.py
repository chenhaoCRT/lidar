import numpy as np, cv2, csv
from pathlib import Path
cv2.setNumThreads(1)
a=np.load('lines.npz')
y=a['line']
rows=list(csv.DictReader(open('pairs.csv')))
assert y.shape==(len(rows),1164)==(918,1164)
rgb=np.zeros(y.shape+(3,),np.uint8)
for i,r in enumerate(rows):
    assert int(r['index'])==i and abs(float(r['pitch_deg'])-a['imu'][i])<1e-6
    assert Path(r['on']).stat().st_size and np.isfinite(y[i]).sum()==int(r['valid'])
    img=cv2.imread(r['off'])
    assert img.shape==(880,1164,3)
    rgb[i]=img[np.nan_to_num(y[i]).round().astype(int),np.arange(1164),::-1]
np.savez('paired918.npz',imu=a['imu'],line=y,rgb=rgb)
print('918 verified')
