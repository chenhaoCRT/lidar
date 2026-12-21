"""Keep historical motor limits in their original IMU coordinate system."""
import serial, time, struct
from contextlib import contextmanager

REF = (-18, -496)
def legacy(p):
    return p + REF[1]*180/32768

def hardware(p):
    return p - REF[1]*180/32768

def read_reference(s):
    s.reset_input_buffer()
    s.write(bytes.fromhex('ff aa 27 79 00'))  # read XREFROLL and YREFPITCH
    end = time.monotonic()+1
    while time.monotonic()<end:
        if s.read()!=b'U': continue
        b=b'U'+s.read(10)
        if len(b)==11 and b[1]==95 and sum(b[:10])%256==b[10]:
            ref=struct.unpack('<hh',b[2:6])
            if ref!=REF: raise RuntimeError(('IMU reference changed',ref))
            s.reset_input_buffer()
            return
    return False

def verify(s):
    for _ in range(3):
        if read_reference(s) is not False:
            return
    raise RuntimeError('IMU reference unavailable')

@contextmanager
def checked_imu():
    with serial.Serial('/dev/ttyIMU',9600,timeout=.12,exclusive=True) as s:
        verify(s)
        s.timeout=.045
        yield s
