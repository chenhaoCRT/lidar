from web import *
o=dict(upper=30,lower=-81,step=.1,exposure=50,gain=60,delay=25,threshold=14,focal=18,baseline=110,offset=-4,near=2000,run='scan01_20261222_160225')
for bad in [dict(upper=31),dict(lower=-82),dict(lower=29,upper=25),dict(step=.01),dict(delay=0),dict(exposure=float('nan')),dict(gain=255),dict(near=-1)]:
    try: validate(dict(o,**bad))
    except ValueError: continue
    raise AssertionError(bad)
assert stop.exists() and not active()
try: command('start',o)
except ValueError: pass
else: raise AssertionError
print('validation passed')
t=time.time()
try:
    command('preview',o)
    time.sleep(7)
    assert (C/'live.jpg').stat().st_mtime>t
    print('live',status())
finally: end_preview()
command('compute',o)
import web
while web.phase!='空闲': time.sleep(.3)
print(web.note, status())
assert stop.exists() and o['run'] in status()['done']
