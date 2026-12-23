import os, subprocess, re, sys, time
from pathlib import Path
from PIL import ImageGrab
import numpy as np
import cv2
sys.path.insert(0,str(Path('laser_v1').resolve()))
import json
from params import validate
from instruments import report,jog
from travel import glide,advance,reach,settled
import threading
from live import publish
cfg=validate(json.loads(Path('console/job.json').read_text()))
if cfg.get('operation')=='laser':
 from laser import align,gpio
 if (__name__!='__main__' or sys.argv[1:]!=['--scan'] or gpio() is not False
     or not 0<=time.time()-cfg.get('issued',0)<4):
  raise SystemExit(2)
 def request_light(value):
  print(value,flush=True)
  if sys.stdin.readline().strip()!='OK': raise RuntimeError('relay refused')
 align(request_light)
 raise SystemExit(0)
def safe():
 # Only the operator's STOP marker ends a job: it does not depend on the control page being connected.
 return not Path('laser_v1/STOP').exists()
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
os.environ['DISPLAY']=':0'
cv2.setNumThreads(1)
to_limit=cfg.get('operation') in ('top','bottom')
manual=cfg.get('operation') in ('jog','top','bottom')
root=Path('console') if manual else Path('captures')/time.strftime('scan01_%Y%m%d_%H%M%S')
if not manual:
 root.mkdir()
 (root/'settings.json').write_text(json.dumps(cfg))
 Path('console/current').write_text(root.name)
import traceback
_trace_file=(root/('jog.log' if manual else 'diagnostic.log')).open('a',buffering=1)
corrections=0
def trace(*values):
 global corrections
 if values[0]=='corrected': corrections+=1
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
def stage(label,p,goal,start=None,valid=None):
 info=dict(label=label,pitch=round(p,3),goal=goal,remaining=round(abs(goal-p),2),
           corrections=corrections,valid=valid,count=len(rows),at=time.time())
 if start is not None:
  info['percent']=round(min(100,max(0,100*(1-abs(goal-p)/max(.001,abs(goal-start))))),1)
 tmp=Path('console/stage.tmp')
 tmp.write_text(json.dumps(info))
 tmp.replace('console/stage.json')
 print(label,round(p,3),goal,corrections,flush=True)

def positioning_preview(done):
 while not done.is_set():
  try: publish(small(snap()))
  except Exception as e:
   trace('preview error',str(e))
   return
  done.wait(.12)
def preview_depth(line,n):
 global depth_rows
 if not n:
  depth_rows=[]
  global vanishing
  c=json.loads(Path('console/calibration.json').read_text())
  vanishing=c['laser_y_at_center_px']+c['slope_y_per_x']*(np.arange(len(line))-581.5)+cfg['focal']/.0152*cfg['baseline']/950
 denom=vanishing-line
 z=np.divide(cfg['focal']/.0152*cfg['baseline'],denom,out=np.zeros_like(line),where=denom>8)
 rgb=cv2.applyColorMap(np.clip((1100-z)*.3,0,255).astype('uint8')[None,:],cv2.COLORMAP_TURBO)[0]
 rgb[z==0]=0
 depth_rows.append(rgb)
 if n%3==0:
  cv2.imwrite('console/depth.tmp.jpg',np.asarray(depth_rows)[::-1])
  os.replace('console/depth.tmp.jpg','console/depth.jpg')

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
 publish(light,'live_on')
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
 stage('逐点采集',(q+r)/2,cfg['lower'],valid=int(np.isfinite(line).sum()))
 try: preview_depth(line,n)
 except Exception as error: trace('preview',str(error))
 with (root/'pairs.csv').open('a') as h:
  if not n: print('index,pitch_deg,on,off,valid',file=h)
  print('%d,%.6f,%04d_on.png,%04d_off.png,%d'%(n,angles[-1],n,n,np.isfinite(line).sum()),file=h)
 if n%25==0:
  np.savez(root/'partial.npz',raw_pitch=angles,laser_y=rows)
  print('pair',n,q,np.isfinite(line).sum())
 if n==0: trace('signal columns',int(np.isfinite(line).sum()))
def finish():
 if rows:
  np.save(root/'imu_pitch.npy',np.array(angles))
  np.savez_compressed(root/'lines.npz',imu=angles,line=rows)
  print('OUTPUT',root)
from pathlib import Path
import time, math, serial, fcntl, struct, sys
from imu.imu_reference import checked_imu, legacy, hardware
from jh_foc42v3_driver.jh_foc42v3 import JhFoc42V3,MODE_POS,MODE_IDLE
def still(seconds=10,near=None):
 """Tilt reading at rest; see travel.settled."""
 return settled(sample,time.sleep,time.monotonic,seconds,near)
def quiet(read):
 """A reading that is only for display: a silent IMU must not fail a job that has already finished."""
 try: return read()
 except RuntimeError as err: return str(err)
def run():
 print('preflight',m.status(),flush=True)
 p0=still()
 check(LOW<p0<=HIGH,'start')
 print('initial',p0,flush=True)
 relay('OFF')
 if sys.argv[1:]==['--test']:
  frame(p0)
  return
 if sys.argv[1:]!=['--scan']: return
 rows.clear()
 angles.clear()
 try:
  check(safe(),'operator stop')
  m.set_mode(MODE_POS)
  start=time.monotonic()
  # One continuous move down to the lower limit (the larger angle), topped up until the tilt reading
  # agrees. It stops 0.1 degree short of the end of the range so the reading stays inside it.
  goal=min(cfg['upper'],29.9)
  stage('到下限',p0,goal,p0)
  p=reach(m,goal,tilt,lambda:not safe(),trace,lambda p:stage('到下限',p,goal,p0),start=p0)
  preview_done.set()
  preview_thread.join(4)
  check(not preview_thread.is_alive(),'camera timeout')
  m.read_lines()
  m.set_position_profile(15,400,400)
  # The frames are labelled with the fused angle, which creeps for a few seconds after a fast stop:
  # let it settle before the first one. Its say is not waited for longer than ten seconds.
  still(10,near=p)
  first,goal,step=p,cfg['lower'],cfg['step']
  # How far the scan has got is read from the encoder, counted from the first frame's angle. The
  # tilt reading only labels the frames, so a reading that lags cannot carry the axis past the limit.
  ref=m.get_position()
  frame(first)
  for i in range(math.ceil(abs(goal-first)/step*1.2)+3):
   p=first+(m.get_position()-ref)/50
   if p-goal<=step+.02: break
   check(time.monotonic()-start<4200,'timeout')
   frame(advance(m,sample,p,step,-1,lambda:not safe(),time.sleep,trace))
  stage('保存扫描',p,goal)
 except BaseException:
  m.stop()
  raise
 finally:
  m.set_mode(MODE_IDLE)
 print('end',m.status(),quiet(sample),flush=True)
def check(ok,msg):
 if not ok: trace('check failed',msg)
 if not ok: raise RuntimeError(msg)
# The tilt reading may lag or run a little past the travel range (-81.4 to 30) while the axis
# settles; only half a degree past it counts as out of range.
LOW,HIGH=-81.9,30.5
# Seconds to wait for a usable IMU angle frame; only an IMU silent for this long stops a job.
IMU_WAIT=2
last_report=0
gravity=None    # tilt from the accelerometer alone, refreshed by sample()
def sample():
 global last_report,gravity
 s.reset_input_buffer()
 end=time.monotonic()+IMU_WAIT
 acc=None
 gyro=None
 latest=None
 while time.monotonic()<end:
  if s.read()!=bytes([85]): continue
  b=s.read(10)
  if len(b)!=10 or (85+sum(b[:-1]))%256!=b[-1]: continue
  x,y,z=[n/32768 for n in struct.unpack('<hhh',b[1:7])]
  if b[0]==81: acc=(x*16,y*16,z*16)
  if b[0]==82: gyro=[round(v*2000,2) for v in (x,y,z)]
  if b[0]==83:
   p=legacy(y*180)
   g=None if acc is None else math.degrees(math.atan2(-acc[0],acc[2]))
   trace('imu',p,g,acc)
   latest=(x,y,z,p,g)
   # A frame the accelerometer does not confirm (vibration, a transient) or that falls outside the
   # travel range gives way to the next one; by itself it never stops the job.
   if g is not None and abs(g-p)<8 and abs(acc[1])<.15 and .85<math.sqrt(sum(v*v for v in acc))<1.15 and LOW<p<=HIGH: break
 if latest is None: raise RuntimeError('IMU timeout')
 x,y,z,p,g=latest
 gravity=g
 check(LOW<p<=HIGH,'travel limit')
 if time.monotonic()-last_report>.55:
  report(m,(x*180,p,z*180),gyro)
  last_report=time.monotonic()
 return p
def tilt(count=12):
    """Where the axis is, from the accelerometer alone: the mean of `count` readings, about a third of
    a second. It answers as soon as the axis has stopped, while the fused angle creeps for seconds
    after a fast move, so it is what positions are checked against."""
    readings=[]
    while len(readings)<count:
        sample()
        if gravity is not None: readings.append(gravity)
    return sum(readings)/count
if __name__=='__main__':
 if manual:
  if sys.argv[1:]!=['--scan']: raise SystemExit(2)
  with checked_imu() as s,JhFoc42V3.open('/dev/ttyLIDARMOTOR') as m:
   fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
   if to_limit:
    # The job is named as the page names it: top is the upper limit, where the angle is smallest on
    # this rig; bottom the lower limit, where it is largest.
    goal=cfg['lower' if cfg['operation']=='top' else 'upper']
    label='上限' if cfg['operation']=='top' else '下限'
    p0=sample()
    check(safe() and LOW<p0<=HIGH and Path('/sys/class/gpio/gpio84/value').read_text().strip()=='1','limit preflight')
    try:
     m.set_mode(MODE_POS)
     stage('到'+label,p0,goal,p0)
     reach(m,goal,tilt,lambda:not safe(),trace,lambda p:stage('到'+label,p,goal,p0),start=p0)
     stage(label+'到位',goal,goal)
    except BaseException:
     m.stop()
     raise
    finally: m.set_mode(MODE_IDLE)
   else: jog(m,cfg,lambda:not safe(),tilt,trace,MODE_POS,MODE_IDLE)
   last_report=0
   quiet(sample)
  raise SystemExit(0)
 with AsiCamera.open() as cam,checked_imu() as s,JhFoc42V3.open('/dev/ttyLIDARMOTOR') as m:
  fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
  cam.set_roi(width=4656,height=3520,img_type=AsiImgType.RAW8)
  cam.set_gain(int(cfg['gain']))
  print('gain',cam.get_gain())
  preview_done=threading.Event()
  preview_thread=threading.Thread(target=positioning_preview,args=(preview_done,),daemon=True)
  preview_thread.start()
  try: run()
  finally:
   preview_done.set()
   preview_thread.join()
   finish()
