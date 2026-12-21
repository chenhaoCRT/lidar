from pathlib import Path
import time, math, serial, fcntl, struct, sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from imu.imu_reference import checked_imu, legacy, hardware
from jh_foc42v3_driver.jh_foc42v3 import JhFoc42V3,MODE_POS,MODE_IDLE

PERIOD=.1
def plan(p):
 check(-55<p<-8,'start range')
 n=math.floor((23-p)*10)
 return [1]*n+[-1]*(math.floor((p+85)*10)+n)

def ready():
 a=m.status()
 print('preflight',a,flush=True)
 check(a['mode']==MODE_IDLE and abs(a['speed'])<1,'idle/speed')
 return a

def run():
 p0=sample()
 route=plan(p0)
 print('plan',p0,route.count(1),route.count(-1),len(route)*PERIOD,flush=True)
 ready()
 check(abs(sample()-p0)<.12,'unstable')
 ready()
 if sys.argv[1:]!=['--one-cycle']: return
 try:
  m.set_mode(MODE_POS)
  m.set_position_profile(15,400,400)
  origin=m.get_position()
  check(abs(sample()-p0)<.15,'mode drift')
  count=0
  prev=p0
  last=None
  anchor=p0
  streak=0
  for i,d in enumerate(route+[0]):
   if last is not None:
    time.sleep(max(0,last+.065-time.monotonic()))
    p=sample(False)
    pos=m.get_position()
    check(abs(pos-origin-count*5)<3,('encoder',pos,count))
    check(abs(p-prev)<.32 and abs(p-p0-count/10)<2,('tracking',p,prev,count))
    if streak==5:
     check(.15<(p-anchor)*route[i-1]<.85,('direction',anchor,p))
    prev=p
    if i%10==0 or d!=route[i-1]: print(i,count,p,pos,flush=True)
    if not d: break
    wait=last+PERIOD-time.monotonic()
    check(wait>-.025,('late',wait))
    if wait>0: time.sleep(wait)
   if streak==5 or (i and d!=route[i-1]):
    anchor=prev
    streak=0
   streak+=1
   check(-85.25<prev+.1*d<23.25,'endpoint')
   last=time.monotonic()
   m.move_relative(d*5)
   count+=d
 except BaseException:
  m.stop()
  raise
 finally:
  m.set_mode(MODE_IDLE)
 print('end',m.status(),sample())
def check(ok,msg):
 if not ok: raise RuntimeError(msg)
def sample(clear=True):
 if clear: s.reset_input_buffer()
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
   check(abs(math.sqrt(ax*ax+ay*ay+az*az)-1)<0.09 and abs(ay)<0.09 and abs(g-p)<3 and abs(x*180)<6,('gravity',acc,p,g))
   check(-82<p<20 and -83<g<21,('range',p,g))
   return p
 raise RuntimeError('IMU timeout')
if __name__=='__main__':
 with checked_imu() as s,JhFoc42V3.open('/dev/ttyLIDARMOTOR') as m:
  fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
  run()

