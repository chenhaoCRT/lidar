from pathlib import Path
import csv
ds=[Path('../pitch30_20261220_163335'),Path('../pitch30_20261220_163628')]
n=0
with open('pairs.csv','w',newline='') as f:
 w=csv.writer(f)
 w.writerow(['index','pitch_deg','on','off'])
 for d in ds:
  with (d/'pairs.csv').open() as inp:
   for i,row in enumerate(csv.DictReader(inp)):
    assert i==int(row['index'])
    angle=float(row['pitch_deg'])
    if n: assert 0.05<prev-angle<.9,(n,prev,angle)
    prev=angle
    w.writerow([n,angle,d/row['on'],d/row['off']])
    n+=1
print(n,prev)
