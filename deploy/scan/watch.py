import subprocess,select,time,signal,os
from pathlib import Path
pin=Path('/sys/class/gpio/gpio84/value')
stop=Path('laser_v1/STOP')
def setpin(v):
    pin.write_text(v)
    if pin.read_text().strip()!=v: raise RuntimeError('GPIO84')
def halt(*a): raise SystemExit(2)
signal.signal(signal.SIGTERM,halt)
if stop.exists() or pin.read_text().strip()!='1': raise SystemExit(1)
proc=subprocess.Popen(['/usr/sbin/runuser','-u','HwHiAiUser','--','/usr/local/miniconda3/bin/python3','-Bu','console/motion.py','--scan'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0,stderr=subprocess.STDOUT)
buf=b''
limit=time.monotonic()+30
on=False
try:
    while True:
        if stop.exists() and on:
            setpin('1')
            on=False
        if time.monotonic()>limit: raise RuntimeError('watchdog')
        if not select.select([proc.stdout],[],[],.08)[0]: continue
        b=os.read(proc.stdout.fileno(),4096)
        if not b: break
        buf+=b
        while b'\n' in buf:
            msg,buf=buf.split(b'\n',1)
            if msg in (b'ON',b'OFF'):
                on=msg==b'ON'
                denied=on and stop.exists()
                setpin('0' if on and not denied else '1')
                proc.stdin.write(b'NO\n' if denied else b'OK\n')
                limit=time.monotonic()+(2 if on else 30)
            else:
                print(msg.decode(errors='replace'))
                if not on: limit=time.monotonic()+30
    raise SystemExit(proc.wait())
finally:
    setpin('1')
