from pathlib import Path
import time, math, serial, fcntl, struct, sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from imu.imu_reference import checked_imu, legacy, hardware
from jh_foc42v3_driver.jh_foc42v3 import JhFoc42V3,MODE_POS,MODE_IDLE

PERIOD=.1
# Camera level expressed in raw IMU Pitch degrees. Keep safety checks in raw coordinates.
CAMERA_ZERO=0.0
def camera_pitch(raw):
 return CAMERA_ZERO-raw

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
 check((-81.3<legacy(p0)<.2) and abs(sample()-p0)<.15,'start')
 ready()
 print('raw',p0,'camera',camera_pitch(p0),flush=True)
 if sys.argv[1:]!=['--zero'] or abs(camera_pitch(p0))<=.06: return
 try:
  m.set_mode(MODE_POS)
  m.set_position_profile(15,400,400)
  origin=m.get_position()
  p=sample()
  check(abs(p-p0)<.15,'mode drift')
  net=0
  start=time.monotonic()
  for goal,d in [(CAMERA_ZERO,1 if p<CAMERA_ZERO else -1)]:
   history=[p]
   budget=math.ceil(abs(goal-p)*11)+3
   last=None
   for i in range(1,budget+1):
    if (goal-p)*d<=.06: break
    if last is not None:
     wait=last+PERIOD-time.monotonic()
     check(wait>-.025,('late',wait))
     if wait>0: time.sleep(wait)
    check(time.monotonic()-start<215,'timeout')
    check(-81.4<legacy(p+.1*d)<.25,'boundary')
    last=time.monotonic()
    m.move_relative(d*5)
    net+=d
    time.sleep(.065)
    try:
     q=sample(False)
    except (Backlog,GravityMismatch) as reason:
     print('holding',str(reason),flush=True)
     time.sleep(.2)
     q=sample()
     check(abs(sample()-q)<.12,'unstable gravity')
     last=None
    pos=m.get_position()
    check(abs(pos-origin-net*5)<3,('encoder',pos,net))
    check(abs(q-p)<.32 and -81.5<legacy(q)<19.5,('jump',p,q))
    history.append(q)
    if i>=7: check(.21<(q-history[-8])*d<1.15,('direction',p,q))
    if i>=50: check(abs((q-history[-51])*d-5)<.9,('local tracking',q))
    p=q
    if i%50==0: print(round(time.monotonic()-start,3),i,p,round(p-p0-net/10,3),flush=True)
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
 time.sleep(.6)
 raw=sample()
 print('end',m.status(),'raw',raw,'camera',camera_pitch(raw))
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
   return hardware(p)
 raise RuntimeError('IMU timeout')
if __name__=='__main__':
 with checked_imu() as s,JhFoc42V3.open('/dev/ttyLIDARMOTOR') as m:
  fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
  run()

