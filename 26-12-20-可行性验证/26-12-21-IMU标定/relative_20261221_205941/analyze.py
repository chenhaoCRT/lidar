import csv,math,statistics as st
from pathlib import Path
p=Path(__file__).parent
with (p/'points.csv').open() as f:
 rows=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
assert len(rows)==43,len(rows)
r0=rows[0]
assert rows[3]['target_deg']==15 and rows[21]['target_deg']==-75 and rows[39]['target_deg']==15
diffs=[];errors=[];merrors=[]
with (p/'relative.csv').open('w',newline='') as f:
 w=csv.writer(f)
 w.writerow(['nominal_deg','imu_decreasing','imu_increasing','imu_mean','imu_minus_motor_relative_deg','direction_difference_deg','acc_norm_g'])
 for i in range(3,22):
  a,b=rows[i],rows[42-i]
  x=a['target_deg']
  assert x==b['target_deg']
  y=(a['pitch']+b['pitch'])/2
  e=y-r0['pitch']-(a['motor_div50']+b['motor_div50'])/2
  diff=a['pitch']-b['pitch']
  g=math.sqrt(sum(a[k]**2 for k in ['ax','ay','az']))
  w.writerow([x,a['pitch'],b['pitch'],y,e,diff if 3<i<21 else '',g])
  if 3<i<21:diffs.append(abs(diff))
  errors.append(e)
  if i%3==0:print(x,round(y,4),round(e,4),round(diff,4),round(g,4))
print('start/end',r0['pitch'],rows[-1]['pitch'],'max/mean directional',max(diffs),st.mean(diffs),'motor max',max(abs(r['motor_div50']-r['target_deg']) for r in rows),'max error',max(map(abs,errors)))
