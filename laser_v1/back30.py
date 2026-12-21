import os, subprocess, re, sys, time
from pathlib import Path
from PIL import ImageGrab
import numpy as np
import cv2
import scan
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
os.environ['DISPLAY']=':0'
cv2.setNumThreads(1)
root=Path('captures')/time.strftime('pitch30_%Y%m%d_%H%M%S')
root.mkdir()
print('OUTPUT',root,flush=True)
rows=[]
angles=[]
import shutil
from lidar_system.camera import AsiCamera,AsiImgType,demosaic_bayer
def relay(state):
 print(state,flush=True)
 check(sys.stdin.readline().strip()=='OK','relay')
 time.sleep(.025)
def snap():
 return cam.capture_snap(exposure_us=50000,timeout_s=2).data
def small(raw):
 return cv2.resize(demosaic_bayer(raw,cam.info.bayer_pattern),(1164,880),interpolation=cv2.INTER_LINEAR)
def frame(p):
 check(not Path('laser_v1/STOP').exists(),'operator stop')
 check(shutil.disk_usage(root).free>1500000000,'storage')
 q=sample()
 check(abs(q-p)<.18,'unstable before pair')
 try:
  stamp=time.monotonic()
  relay('ON')
  light=snap()
 finally:
  relay('OFF')
 elapsed=time.monotonic()-stamp-.025
 dark=snap()
 light,dark=small(light),small(dark)
 if len(rows)%10==0: print('timing',len(rows),round(elapsed,3),round(time.monotonic()-stamp,3))
 r=sample()
 check(abs(q-r)<.16,'unstable pair')
 n=len(rows)
 for name,img in [('on',light),('off',dark)]:
  check(cv2.imwrite(str(root/('%04d_%s.png'%(n,name))),img,[cv2.IMWRITE_PNG_COMPRESSION,1]),'save')
 diff=cv2.subtract(light,dark).max(axis=2)[449:,:].astype(float)
 peak=diff.argmax(axis=0)
 w=np.where(abs(np.arange(len(diff))[:,None]-peak)<=14,np.maximum(diff-6,0),0)
 line=449+(w*np.arange(len(diff))[:,None]).sum(axis=0)/np.maximum(1,w.sum(axis=0))
 line[(diff.max(axis=0)<14)|(w.sum(axis=0)<40)]=np.nan
 angles.append(hardware((q+r)/2))
 rows.append(line)
 with (root/'pairs.csv').open('a') as h:
  if not n: print('index,pitch_deg,on,off,valid',file=h)
  print('%d,%.6f,%04d_on.png,%04d_off.png,%d'%(n,angles[-1],n,n,np.isfinite(line).sum()),file=h)
 if n%25==0:
  np.savez(root/'partial.npz',raw_pitch=angles,laser_y=rows)
  print('pair',n,q,np.isfinite(line).sum())
 if n==0: check(np.isfinite(line).sum()>30,'no signal')
def finish():
 if rows:
  np.save(root/'imu_pitch.npy',np.array(angles))
  np.savez_compressed(root/'lines.npz',imu=angles,line=rows)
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
 check((-1.02<p0<-.84) and abs(sample()-p0)<.15,'start')
 ready()
 print('initial',p0,flush=True)
 relay('OFF')
 if sys.argv[1:]==['--test']:
  frame(p0)
  return
 if sys.argv[1:]!=['--scan']: return
 rows.clear()
 angles.clear()
 try:
  m.set_mode(MODE_POS)
  m.set_position_profile(30,400,400)
  origin=m.get_position()
  previous_pos=origin
  p=sample()
  check(abs(p-p0)<.15,'mode drift')
  check(not Path('laser_v1/STOP').exists(),'stop')
  m.move_relative(25)
  time.sleep(.5)
  previous_pos=m.get_position()
  p=sample()
  check(abs(previous_pos-origin-25)<2 and -.58<p<-.27,('backfill',p))
  print('backfill',p)
  net=0
  start=time.monotonic()
  for goal,d in [(-81,-1)]:
   history=[p]
   if d<0: frame(p)
   budget=math.ceil(abs(goal-p)*2.3)+3
   last=None
   for i in range(1,budget+1):
    if (goal-p)*d<=(.18 if d>0 else .28): break
    if last is not None:
     wait=last+PERIOD-time.monotonic()
     check(wait>-.6,('late',wait))
     if wait>0: time.sleep(wait)
    check(time.monotonic()-start<3600,'timeout')
    step=min(.5,29.94-p) if d>0 else -.5
    check(-81.4<p+step<=29.95,'boundary')
    last=time.monotonic()
    check(not Path("laser_v1/STOP").exists(),"operator stop")
    m.move_relative(round(step*50,4))
    net+=step*2
    time.sleep(.30)
    try:
     q=sample(True)
    except (Backlog,GravityMismatch) as reason:
     print('holding',str(reason),flush=True)
     time.sleep(.2)
     q=sample()
     check(abs(sample()-q)<.12,'unstable gravity')
     last=None
    pos=m.get_position()
    if abs((pos-previous_pos)-50*step)>=3:
     time.sleep(.2)
     pos=m.get_position()
     q=sample()
     last=None
    if abs(pos-previous_pos+50)<1 and -80.7<q<0 and .85<p-q<1.15:
     check(not Path('laser_v1/STOP').exists(),'stop')
     print('backfill once',q,pos,previous_pos)
     m.move_relative(25)
     time.sleep(.5)
     pos=m.get_position()
     q=sample()
     check(abs(pos-previous_pos+25)<2,'correction failed')
    check(abs((pos-previous_pos)-50*step)<3,('encoder',pos,previous_pos))
    previous_pos=pos
    check(min(.10,abs(step)*.3)<(q-p)*d<.88 and -81.5<q<=30,('jump',p,q))
    history.append(q)
    if i>=10: check((q-history[-11])*d>0,'no forward progress')
    p=q
    if d<0:
     frame(p)
     last=None
    if i%10==0: print(round(time.monotonic()-start,3),i,p,round(p-p0-net/2,3),flush=True)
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
   check(-82<p<=30 and -83<g<31 and abs(x*180)<6,('range',p,g))
   norm=math.sqrt(ax*ax+ay*ay+az*az)
   check(abs(norm-1)<.09 and abs(ay)<.09 and abs(g-p)<8,('gravity',acc,p,g))
   if abs(g-p)>=3: raise GravityMismatch((p,g))
   return p
 raise RuntimeError('IMU timeout')
if __name__=='__main__':
 with AsiCamera.open() as cam,checked_imu() as s,JhFoc42V3.open('/dev/ttyLIDARMOTOR') as m:
  fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
  cam.set_roi(width=4656,height=3520,img_type=AsiImgType.RAW8)
  cam.set_gain(60)
  print('gain',cam.get_gain())
  try: run()
  finally: finish()
