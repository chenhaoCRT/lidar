"""Passive telemetry and continuous jogs of 0.1-10 degrees."""
import json, time, struct
from pathlib import Path
from travel import glide

state=Path('console/instruments.json')
def report(m,angles,gyro):
    data=dict(at=time.time(),rpy=[round(a,3) for a in angles],
              gyro=gyro,angle=None,position=None,mode=None)
    if m is not None:
        data.update(angle=m.get_angle(),position=m.get_position(),mode=m.get_mode())
    tmp=state.with_suffix('.tmp')
    tmp.write_text(json.dumps(data,allow_nan=False))
    tmp.replace(state)
    return data

def frame(b):
    if len(b)!=10 or (85+sum(b[:-1]))%256!=b[-1]: return None
    return tuple(v/32768 for v in struct.unpack('<hhh',b[1:7]))

def telemetry():
    try:
        data=json.loads(state.read_text())
        data['age']=round(time.time()-data.pop('at'),2)
        return data if 0<=data['age']<5 else None
    except (OSError,ValueError,KeyError): return None

def read_idle():
    import fcntl
    from imu.imu_reference import checked_imu,legacy
    from jh_foc42v3_driver.jh_foc42v3 import JhFoc42V3
    with checked_imu() as s:
        end=time.monotonic()+1
        gyro=None
        while time.monotonic()<end:
            if s.read()!=b'U': continue
            b=s.read(10)
            v=frame(b)
            if v is None: continue
            if b[0]==82: gyro=[round(x*2000,2) for x in v]
            if b[0]==83 and gyro is not None:
                angles=(v[0]*180,legacy(v[1]*180),v[2]*180)
                if Path('/dev/ttyLIDARMOTOR').is_char_device():
                    try:
                        with JhFoc42V3.open('/dev/ttyLIDARMOTOR',attempts=1) as m:
                            fcntl.flock(m.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
                            return report(m,angles,gyro)
                    except Exception as exc:
                        print('motor unavailable',exc,flush=True)
                return report(None,angles,gyro)
    raise ValueError('IMU 超时')

def angle(delta):
    """A jog request in degrees: 0.1 to 10, in 0.01 steps."""
    if type(delta) not in (int,float) or not .1<=abs(delta)<=10:
        raise ValueError('点动角度应在 0.1° 到 10° 之间')
    return (-1 if delta<0 else 1)*round(abs(delta)*100)/100

def target(cfg,p):
    delta=angle(cfg.get('delta'))
    lo,hi=max(-81,cfg['lower']),min(29.95,cfg['upper'])
    if not (lo<=p<=hi and lo+.04<=p+delta<=hi-.04):
        raise ValueError('已到限位或当前位置超出设置范围')
    return p+delta

def jog(m,cfg,stopped,sample,trace,position_mode,idle_mode,sleep=time.sleep,clock=time.monotonic):
    """One continuous move of cfg['delta'] degrees. The request was checked against the limits before
    the job started; nothing here cancels it except the operator stop. The axis does not always turn
    as far as the encoder counts, so the move is compared with the tilt reading (`sample`, read once
    the axis has stopped) and topped up once."""
    delta=angle(cfg['delta'])
    before=sample()
    try:
        m.set_mode(position_mode)
        glide(m,round(delta*50,4),stopped,trace,None,sleep,clock)
        sleep(.3)
        gap=delta-(sample()-before)
        if abs(gap)>.2: glide(m,round(gap*50,4),stopped,trace,None,sleep,clock)
    except BaseException:
        m.stop()
        raise
    finally:
        m.set_mode(idle_mode)
