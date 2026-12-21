import os,subprocess,select,time,signal
from pathlib import Path
v=Path('/sys/class/gpio/gpio84/value')
def setpin(val):
 v.write_text(val)
 assert v.read_text().strip()==val
def stop(*args):
 raise SystemExit(2)
signal.signal(signal.SIGTERM,stop)
setpin('1')
try:
 proc=subprocess.Popen(['/usr/sbin/runuser','-u','HwHiAiUser','--','/usr/local/miniconda3/bin/python3','-Bu','laser_v1/pair.py','--scan'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0)
 on=False
 while True:
  if not select.select([proc.stdout],[],[],3 if on else 25)[0]: raise RuntimeError('watchdog')
  msg=proc.stdout.readline()
  if not msg: break
  if msg in [b'ON\n',b'OFF\n']:
   on=msg==b'ON\n'
   setpin('0' if on else '1')
   proc.stdin.write(b'OK\n')
  else: print(msg.decode().strip(),flush=True)
 raise SystemExit(proc.wait())
finally:
 setpin('1')