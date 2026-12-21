import numpy as np
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).parent
a=np.loadtxt(p/'validation.csv',delimiter=',',skiprows=1)
f,(ax,b)=plt.subplots(2,1,figsize=(10,6),height_ratios=[2,1],layout='constrained')
for axis in (ax,b):
 axis.axhline(0,color='#567080',lw=.8)
 axis.grid(alpha=.15)
 axis.set_ylabel('Deviation (deg)')
 for i,sl in enumerate([slice(3,22),slice(21,40)]):
  for j,col in enumerate(['#b64e22','#00756a']):
   if axis==b and not j:continue
   axis.plot(a[sl,0],a[sl,4+j],['o-','s--'][i],ms=4,color=col,label=['IMU','Corrected'][j]+['  +15 to -75','  -75 to +15'][i])
ax.legend(ncol=2,fontsize=9)
ax.set_title('Pitch change relative to motor position / 50',loc='left',fontweight='bold')
b.set_title('Corrected deviation (expanded scale)',loc='left')
b.set_xlabel('Nominal motor-side angle / 50 (deg)')
f.savefig(p/'comparison.png',dpi=135)
