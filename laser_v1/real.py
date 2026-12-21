import os, subprocess, re, sys, time
from pathlib import Path
from PIL import ImageGrab
import numpy as np
import cv2
import scan
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
os.environ['DISPLAY']=':0'
cv2.setNumThreads(1)
root=Path('captures')/time.strftime('scan_%Y%m%d_%H%M%S')
root.mkdir()
print('OUTPUT',root,flush=True)
rows=[]
angles=[]
def window():
 w=subprocess.check_output(['xwininfo','-name','ASI Live'],timeout=1).decode()
 x,y,width,height=map(int,re.findall(r'(?:Absolute upper-left [XY]|Width|Height): +([0-9]+)',w))
 if (width,height)!=(1164,880) or 'IsViewable' not in w: raise RuntimeError('window')
 return (x,y,x+width,y+height)
box=window()
def frame(p):
 if window()!=box: raise RuntimeError('window moved')
 rgb=np.asarray(ImageGrab.grab(bbox=box))
 if rgb[:25,:480].mean()>90: raise RuntimeError('preview obscured')
 im=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
 line=scan.stripe(im)
 if len(rows)%100==0: cv2.imwrite(str(root/('sample_%04d.jpg'%len(rows))),im)
 angles.append(hardware(p))
 rows.append(line)
 if len(rows)%25==0: np.savez(root/'partial.npz',raw_pitch=angles,laser_y=rows)
 return np.isfinite(line).sum()
def finish():
 if rows:
  scan.save(root,angles,rows,scan.W,'hardware')
  print('OUTPUT',root)
from pathlib import Path
import time, math, serial, fcntl, struct, sys
from imu.imu_reference import checked_imu, legacy, hardware
from jh_foc42v3_driver.jh_foc42v3 import JhFoc42V3,MODE_POS,MODE_IDLE

PERIOD=.1
def ready():
 a=m.status()
 print('preflight',a,flush=True)
 check(a['mode']==MODE_IDLE and abs(a['speed'])<4,'idle/speed')
 for i in range(12):
  p=sample()
  if not i: ref=p
  e=m.get_encoder()
  check(abs(e-a['encoder'])<=4 and abs(p-ref)<.12,'not stationary')
 check(m.get_mode()==MODE_IDLE and abs(m.get_speed()-a['speed'])<.1,'speed changed')
 return a

def run():
 ready()
 p0=sample()
 check((-55<p0<1 or 16<p0<18.5) and abs(sample()-p0)<.15,'start')
 ready()
 print('initial',p0,flush=True)
 check(frame(p0)>80,'no laser stripe')
 if sys.argv[1:]!=['--scan']: return
 rows.clear()
 angles.clear()
 try:
  m.set_mode(MODE_POS)
  m.set_position_profile(15,400,400)
  origin=m.get_position()
  p=sample()
  check(abs(p-p0)<.15,'mode drift')
  net=0
  start=time.monotonic()
  for goal,d in [(19,1),(-81,-1)]:
   history=[p]
   if d<0: frame(p)
   budget=math.ceil(abs(goal-p)*11)+3
   last=None
   for i in range(1,budget+1):
    if (goal-p)*d<=.08: break
    if last is not None:
     wait=last+PERIOD-time.monotonic()
     check(wait>-.6,('late',wait))
     if wait>0: time.sleep(wait)
    check(time.monotonic()-start<580,'timeout')
    check(-81.4<p+.1*d<19.4,'boundary')
    last=time.monotonic()
    m.move_relative(d*5)
    net+=d
    time.sleep(.12)
    try:
     q=sample(True)
    except (Backlog,GravityMismatch) as reason:
     print('holding',str(reason),flush=True)
     time.sleep(.2)
     q=sample()
     check(abs(sample()-q)<.12,'unstable gravity')
     last=None
    pos=m.get_position()
    check(abs(pos-origin-net*5)<3,('encoder',pos,net))
    check(abs(q-p)<.32 and -81.5<q<19.5,('jump',p,q))
    history.append(q)
    if i>=7: check(.21<(q-history[-8])*d<1.15,('direction',p,q))
    if i>=50: check(abs((q-history[-51])*d-5)<.9,('local tracking',q))
    p=q
    if d<0: frame(p)
    if i%10==0: print(round(time.monotonic()-start,3),i,p,round(p-p0-net/10,3),flush=True)
   check(abs(p-goal)<.35,('travel budget',p))
   time.sleep(.3)
   p=sample()
   check(abs(p-goal)<.5,('settling',p))
   print('reached',goal,p,flush=True)
 except BaseException:
  m.stop()
  raise
 finally:
  m.set_mode(MODE_IDLE)
 print('end',m.status(),sample())
def check(ok,msg):
 if not ok: raise RuntimeError(msg)
class Backlog(RuntimeError): pass
class GravityMismatch(RuntimeError): pass
def sample(clear=True):
 if clear: s.reset_input_buffer()
 elif s.in_waiting>66: raise Backlog('queued IMU')
 start=time.monotonic()
 acc=None
 while time.monotonic()-start<0.2:
  if s.read()!=bytes([85]): continue
  b=s.read(10)
  if len(b)!=10 or (85+sum(b[:-1]))%256!=b[-1]: continue
  x,y,z=[n/32768 for n in struct.unpack('<hhh',b[1:7])]
  if b[0]==81: acc=(x*16,y*16,z*16)
  if b[0]==83 and acc:
   ax,ay,az=acc
   p=legacy(y*180)
   g=math.degrees(math.atan2(-ax,az))
   check(-82<p<20 and -83<g<21 and abs(x*180)<6,('range',p,g))
   norm=math.sqrt(ax*ax+ay*ay+az*az)
   check(abs(norm-1)<.09 and abs(ay)<.09 and abs(g-p)<8,('gravity',acc,p,g))
   if abs(g-p)>=3: raise GravityMismatch((p,g))
   return p
 raise RuntimeError('IMU timeout')
if __name__=='__main__':
 with checked_imu() as s,JhFoc42V3.open('/dev/ttyLIDARMOTOR') as m:
  fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
  try: run()
  finally: finish()
