import os, subprocess, re, sys, time
from pathlib import Path
from PIL import ImageGrab
import numpy as np
import cv2
sys.path.insert(0,str(Path('laser_v1').resolve()))
import json
from params import validate
from live import publish
cfg=validate(json.loads(Path('console/job.json').read_text()))
def safe():
 return not Path('laser_v1/STOP').exists() and abs(time.time()-Path('console/lease').stat().st_mtime)<15
from step_guard import advance
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
os.environ['DISPLAY']=':0'
cv2.setNumThreads(1)
root=Path('captures')/time.strftime('scan01_%Y%m%d_%H%M%S')
root.mkdir()
(root/'settings.json').write_text(json.dumps(cfg))
Path('console/current').write_text(root.name)
import traceback
_trace_file=(root/'diagnostic.log').open('x',buffering=1)
def trace(*values):
 try: print(time.monotonic(),*values,file=_trace_file,flush=True)
 except OSError: pass
def _on_error(kind,error,tb):
 try: traceback.print_exception(kind,error,tb,file=_trace_file)
 finally: sys.__excepthook__(kind,error,tb)
sys.excepthook=_on_error
trace('start',time.time())
print('OUTPUT',root,flush=True)
rows=[]
angles=[]
import shutil
from lidar_system.camera import AsiCamera,AsiImgType,demosaic_bayer
def relay(state):
 print(state,flush=True)
 check(sys.stdin.readline().strip()=='OK','relay')
 time.sleep(cfg['delay']/1000)
def snap():
 return cam.capture_snap(exposure_us=int(cfg['exposure']*1000),timeout_s=2).data
def small(raw):
 return cv2.resize(demosaic_bayer(raw,cam.info.bayer_pattern),(1164,880),interpolation=cv2.INTER_LINEAR)
def frame(p):
 check(not Path('laser_v1/STOP').exists(),'operator stop')
 check(shutil.disk_usage(root).free>1500000000,'storage')
 q=sample()
 try:
  stamp=time.monotonic()
  check(safe(),'operator stop')
  relay('ON')
  light=snap()
 finally:
  relay('OFF')
 elapsed=time.monotonic()-stamp-.025
 dark=snap()
 light,dark=small(light),small(dark)
 if len(rows)%10==0: print('timing',len(rows),round(elapsed,3),round(time.monotonic()-stamp,3))
 publish(dark)
 r=sample()
 n=len(rows)
 for name,img in [('on',light),('off',dark)]:
  check(cv2.imwrite(str(root/('%04d_%s.png'%(n,name))),img,[cv2.IMWRITE_PNG_COMPRESSION,1]),'save')
 diff=cv2.subtract(light,dark).max(axis=2)[449:,:].astype(float)
 peak=diff.argmax(axis=0)
 w=np.where(abs(np.arange(len(diff))[:,None]-peak)<=14,np.maximum(diff-6,0),0)
 line=449+(w*np.arange(len(diff))[:,None]).sum(axis=0)/np.maximum(1,w.sum(axis=0))
 line[(diff.max(axis=0)<cfg['threshold'])|(w.sum(axis=0)<40)]=np.nan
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
# Way back up to limit 1 (+30): no frames are taken there, so the steps are larger and quicker than the scan.
RETURN_STEP=.5
RETURN_SLOW=1
RETURN_PERIOD=.25
RETURN_RPM=30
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
 check((-81.3<p0<30) and abs(sample()-p0)<.15,'start')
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
  check(safe() and p0<=cfg['upper']+.05,'stop or above upper')
  m.set_mode(MODE_POS)
  p=sample()
  check(abs(p-p0)<.15,'mode drift')
  net=0
  start=time.monotonic()
  for goal,d in [(cfg['upper'],1),(cfg['lower'],-1)]:
   fast=d>0
   step=RETURN_STEP if fast else cfg['step']
   if fast: check(p<=goal+.05,'current above upper: increase upper')
   check(safe(),'operator stop')
   m.set_position_profile(RETURN_RPM if fast else 15,400,400)
   if not fast: frame(p)
   budget=math.ceil(abs(goal-p)/step*1.2)+(15 if fast else 3)
   last=None
   for i in range(1,budget+1):
    if (goal-p)*d<=(.24 if fast else step+.02): break
    if last is not None:
     wait=last+RETURN_PERIOD-time.monotonic()
     if wait>0: time.sleep(wait)
    check(time.monotonic()-start<4200,'timeout')
    if fast and goal-p<RETURN_SLOW: step=.1
    check(-81.4<p+step*d<=29.95,'boundary')
    last=time.monotonic()
    check(not Path("laser_v1/STOP").exists(),"operator stop")
    trace('command',i,goal,p,step)
    p=advance(m,sample,p,step,d,lambda: not safe(),time.sleep,trace)
    check(cfg['lower']-.1<=p<=cfg['upper']+.06 or (fast and p<cfg['lower']),'soft limit')
    net+=step*d
    print('pitch',p)
    if not fast:
     frame(p)
     last=None
    if i%10==0: print(round(time.monotonic()-start,3),i,p,round(p-p0-net,3),flush=True)
   time.sleep(.3)
   p=sample()
   check(abs(goal-p)<max(.4,step+.15),'travel budget')
   print('reached',goal,p,flush=True)
 except BaseException:
  m.stop()
  raise
 finally:
  m.set_mode(MODE_IDLE)
 print('end',m.status(),sample())
def check(ok,msg):
 if not ok: trace('check failed',msg)
 if not ok: raise RuntimeError(msg)
# Seconds to wait for a readable IMU angle frame; only an IMU silent for this long stops the scan.
IMU_WAIT=2
def sample():
 s.reset_input_buffer()
 end=time.monotonic()+IMU_WAIT
 acc=None
 while time.monotonic()<end:
  if s.read()!=bytes([85]): continue
  b=s.read(10)
  if len(b)!=10 or (85+sum(b[:-1]))%256!=b[-1]: continue
  x,y,z=[n/32768 for n in struct.unpack('<hhh',b[1:7])]
  if b[0]==81: acc=(x*16,y*16,z*16)
  if b[0]==83:
   p=legacy(y*180)
   g=None if acc is None else math.degrees(math.atan2(-acc[0],acc[2]))
   trace('imu',p,g,acc)
   check(-81.4<p<=30 and g is not None and abs(g-p)<8 and abs(acc[1])<.15 and .85<math.sqrt(sum(v*v for v in acc))<1.15,'IMU range/gravity')
   return p
 raise RuntimeError('IMU timeout')
if __name__=='__main__':
 with AsiCamera.open() as cam,checked_imu() as s,JhFoc42V3.open('/dev/ttyLIDARMOTOR') as m:
  fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
  cam.set_roi(width=4656,height=3520,img_type=AsiImgType.RAW8)
  cam.set_gain(int(cfg['gain']))
  print('gain',cam.get_gain())
  try: run()
  finally: finish()
