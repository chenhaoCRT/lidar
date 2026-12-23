"""Manual alignment light. Only the supervisor owns the physical relay."""
import time
from pathlib import Path

def age(file):
    try: return time.time()-Path(file).stat().st_mtime
    except OSError: return float('inf')

def gpio():
    try:
        root=Path('/sys/class/gpio/gpio84')
        if (root/'direction').read_text().strip()!='out': return None
        return {'0':True,'1':False}.get((root/'value').read_text().strip())
    except OSError: return None

def permitted():
    # The laser stays on whatever the control page or the network does; only a STOP marker ends it.
    return not Path('laser_v1/STOP').exists()

def align(send,allowed=permitted,clock=time.monotonic,sleep=time.sleep):
    """Laser on until it is switched off. `allowed` is checked four times a second; by default it is
    the absence of a STOP marker, which 关闭激光 and 停止 set."""
    if not allowed(): raise RuntimeError('alignment not ready')
    try:
        while allowed():
            send('ON')
            sleep(.35)
    finally:
        send('OFF')
