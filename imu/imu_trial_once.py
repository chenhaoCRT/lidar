import time,serial,math,struct,sys,fcntl
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from imu.imu_reference import checked_imu, legacy, hardware
from jh_foc42v3_driver.jh_foc42v3 import JhFoc42V3,MODE_POS,MODE_IDLE
def check(ok,msg):
 if not ok: raise RuntimeError(msg)
def sample():
 s.reset_input_buffer()
 start=time.monotonic()
 acc=None
 while time.monotonic()-start<0.32:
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
   check(-86.2<p<24.5 and -87<g<25,('range',p,g))
   return p
 raise RuntimeError('IMU timeout')
def step(delta):
 global target
 check(0<abs(delta)<=1,'step')
 target+=delta
 m.move_relative(round(delta*50,5))
 time.sleep(0.13+abs(delta)/3.6)
 pos=m.get_position()/50
 check(abs(pos-origin-target)<0.13,('encoder',pos,origin,target))
 p=sample()
 print(round(target,3),round(pos,3),round(p,3),flush=True)
 return p
with checked_imu() as s,JhFoc42V3.open('/dev/ttyLIDARMOTOR') as m:
 fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
 p0=sample()
 print('start',p0,m.status(),flush=True)
 check(-55<p0<-8 and abs(sample()-p0)<.2 and m.get_mode()==MODE_IDLE and abs(m.get_speed())<1,'start condition')
 if sys.argv[1:]!=['--one-cycle']: sys.exit(0)
 target=0
 try:
  m.set_mode(MODE_POS)
  m.set_position_profile(30,300,300)
  origin=m.get_position()/50
  check(abs(sample()-p0)<.25,'mode drift')
  p=step(.6)
  check(.3<abs(p-p0)<.9,('probe',p0,p))
  sign=1 if p>p0 else -1
  print('sign',sign,flush=True)
  for goal in (23,-85):
   for i in range(125):
    if abs(goal-p)<.45: break
    check(abs(sample()-p)<.35,'drift')
    d=max(-1,min(1,goal-p))
    prev=p
    p=step(sign*d)
    check(abs(p-prev-d)<.38 and abs(p-p0-sign*target)<2,('tracking',p,prev,d,target))
   check(abs(goal-p)<.45,'destination')
   print('reached',goal,p,flush=True)
 except BaseException:
  m.stop()
  raise
 finally:
  m.set_mode(MODE_IDLE)
 print('end',m.status(),sample())

