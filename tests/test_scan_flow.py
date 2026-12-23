"""Offline: the control flow of console/motion.py, executed as written (the scan: still, run, check,
sample and tilt; and the manual jobs: limit moves and jogs) against a simulated axis and a simulated
IMU byte stream. No hardware."""
import contextlib,math,struct,sys,threading,types,unittest
from pathlib import Path
from unittest.mock import Mock
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'console'),str(root)]
import travel
from tests.fake_axis import Axis
from instruments import jog
FLOW=(root/'console/motion.py').read_text()
SOURCE=FLOW[FLOW.index('def still('):]
FLOW=SOURCE[:SOURCE.index("if __name__=='__main__':")]    # the functions
# The manual jobs run from this block: limit moves and jogs, up to where the scan takes over.
MANUAL=SOURCE[SOURCE.index("if __name__=='__main__':"):SOURCE.index(' with AsiCamera.open() as cam,')]
AXIS=('duplicate','drop','short','stuck','latency','jitter','loss')
START=12.975    # degrees, where every scan starts
TOP=29.9        # degrees, where a scan starts its frames (0.1 short of the end of the range)

class Imu:
    """Bytes as the IMU sends them: accel, gyro and angle frames, 11 bytes each. The angle it reports
    trails the axis by tau seconds and can stay frozen; the accelerometer answers at once but can be
    upset for a while."""
    def __init__(self,axis,pitch,tau=0,frozen=0,upset=0):
        self.axis,self.true,self.tau=axis,pitch,tau
        self.shown=pitch(axis)
        self.frozen_until=axis.now+frozen
        self.upset_until=axis.now+upset
        self.last=axis.now
        self.stream=b''
    def reset_input_buffer(self): self.stream=b''
    def read(self,n=1):
        while len(self.stream)<n: self.next()
        out,self.stream=self.stream[:n],self.stream[n:]
        return out
    def next(self):
        self.axis.sleep(.01)
        gap=self.true(self.axis)-self.shown
        if self.axis.now>=self.frozen_until:
            self.shown+=gap*(1-math.exp(-(self.axis.now-self.last)/self.tau)) if self.tau else gap
        self.last=self.axis.now
        p=self.shown
        upset=9 if self.axis.now<self.upset_until else 1
        unit=lambda v:int(max(-32768,min(32767,round(v*32768))))
        def frame(kind,x,y,z):
            body=bytes([kind])+struct.pack('<hhh',x,y,z)+bytes(2)
            return bytes([85])+body+bytes([(85+sum(body))%256])
        tilt=self.true(self.axis)
        self.stream+=frame(81,unit(-math.sin(math.radians(tilt))*.0625*upset),0,unit(math.cos(math.radians(tilt))*.0625))
        self.stream+=frame(82,0,0,0)
        self.stream+=frame(83,0,unit(p/180),0)

def scan(start=START,stop_at=None,**faults):
    """Run motion.run() as written. Faults: those of the axis, and tau / frozen / upset for the IMU."""
    a=Axis(**{k:faults[k] for k in AXIS if k in faults})
    a.status=lambda:{}    # printed in the log only
    a.read_lines=lambda *arg:[]
    imu=Imu(a,lambda axis:start+axis.true/50,**{k:faults[k] for k in ('tau','frozen','upset') if k in faults})
    frames,truth,stop,marks,times=[],[],[],[],[]
    read=a.get_position
    def guarded():
        if stop_at is not None and a.now-1000>stop_at: stop.append(1)
        return read()
    a.get_position=guarded
    # The moves run on the fake clock of the axis, not on the wall clock.
    saved=(travel.glide.__defaults__,travel.reach.__defaults__)
    travel.glide.__defaults__=(None,a.sleep,a.clock)
    travel.reach.__defaults__=(None,a.sleep,a.clock,4,None)
    ns=dict(math=math,struct=struct,print=lambda *arg,**kw:None,gravity=None,
            time=types.SimpleNamespace(monotonic=a.clock,sleep=a.sleep),
            sys=types.SimpleNamespace(argv=['motion.py','--scan']),m=a,s=imu,legacy=lambda v:v,
            trace=Mock(),report=Mock(),glide=travel.glide,advance=travel.advance,reach=travel.reach,
            settled=travel.settled,
            cfg=dict(upper=30,lower=-81,step=.1),rows=[],angles=[],safe=lambda:not stop,relay=Mock(),
            preview_done=threading.Event(),preview_thread=Mock(is_alive=lambda:False),
            MODE_POS=3,MODE_IDLE=0,stage=lambda label,p,goal,*arg:marks.append((a.now,label,p)),
            frame=Mock(side_effect=lambda p:(frames.append(p),truth.append(start+a.true/50),times.append(a.now),a.sleep(1.5))))
    exec(FLOW,ns)
    try:
        ns['run']()
        end=''
    except RuntimeError as err: end=str(err)
    finally: travel.glide.__defaults__,travel.reach.__defaults__=saved
    return types.SimpleNamespace(axis=a,frames=frames,truth=truth,ended=end,marks=marks,pitch=start+a.true/50,
                                 returned=times[0] if times else a.now)

class Pin:
    """The laser relay pin as the manual branch reads it: switched off."""
    def read_text(self): return '1'

@contextlib.contextmanager
def opened(thing):
    yield thing

def limit(start,operation,loss=0):
    """Run a limit move or a jog through motion.py's own manual branch, as the motion service does."""
    a=Axis(loss=loss)
    a.read_lines=lambda *arg:[]
    a.ser=types.SimpleNamespace(fileno=lambda:0)
    imu=Imu(a,lambda axis:start+axis.true/50)
    saved=(travel.glide.__defaults__,travel.reach.__defaults__,jog.__defaults__)
    travel.glide.__defaults__=(None,a.sleep,a.clock)
    travel.reach.__defaults__=(None,a.sleep,a.clock,4,None)
    jog.__defaults__=(a.sleep,a.clock)
    marks=[]
    # The IMU and the motor are "opened" onto the fakes, the relay pin reads off, everything else is real.
    ns=dict(math=math,struct=struct,print=lambda *arg,**kw:None,__name__='__main__',
            time=types.SimpleNamespace(monotonic=a.clock,sleep=a.sleep),
            sys=types.SimpleNamespace(argv=['motion.py','--scan']),m=a,s=imu,legacy=lambda v:v,
            trace=Mock(),report=Mock(),glide=travel.glide,advance=travel.advance,reach=travel.reach,
            settled=travel.settled,jog=jog,safe=lambda:True,
            cfg=dict(upper=30,lower=-81,step=.1,delta=.5,operation=operation),
            to_limit=operation in ('top','bottom'),manual=True,MODE_POS=3,MODE_IDLE=0,
            stage=lambda label,p,goal,*arg:marks.append((label,p)),
            checked_imu=lambda:opened(imu),JhFoc42V3=types.SimpleNamespace(open=lambda *arg,**kw:opened(a)),
            fcntl=types.SimpleNamespace(flock=lambda *arg:None,LOCK_EX=2,LOCK_NB=4),
            Path=lambda path:Pin() if path=='/sys/class/gpio/gpio84/value' else Path(path))
    exec(FLOW,ns)
    try:
        exec(MANUAL,ns)
        ended=0
    except SystemExit as done:
        ended=done.code
    finally: travel.glide.__defaults__,travel.reach.__defaults__,jog.__defaults__=saved
    return types.SimpleNamespace(axis=a,ended=ended,marks=marks,pitch=start+a.true/50)

class ManualJobTests(unittest.TestCase):
    def test_limit_moves_arrive_where_the_button_says(self):
        # 上限 is the smaller angle on this rig, 下限 the larger one.
        for operation,target in (('top',-81),('bottom',30)):
            for loss in (0,.035):
                with self.subTest(operation=operation,loss=loss):
                    run=limit(20,operation,loss)
                    self.assertEqual(run.ended,0)    # the job ends normally, nothing is left hanging
                    self.assertLess(abs(run.pitch-target),travel.NEAR,run.pitch)
                    self.assertEqual(run.axis.modes[-1],0)    # the motor is released
                    self.assertEqual(run.axis.stops,0)
    def test_jog(self):
        run=limit(20,'jog')
        self.assertEqual(run.ended,0)
        self.assertAlmostEqual(run.pitch,20.5,delta=travel.NEAR)
        self.assertEqual((run.axis.modes[0],run.axis.modes[-1],run.axis.stops),(3,0,0))

class StopMarkerTest(unittest.TestCase):
    def test_the_motion_program_consults_nothing_but_the_stop_marker(self):
        # `safe` is what every move asks: a lease file or a heartbeat would show up as another call.
        source=(root/'console/motion.py').read_text()
        ns={'Path':lambda path:types.SimpleNamespace(exists=lambda:False)}
        exec(source[source.index('def safe():'):source.index("sys.path.insert(0,str(Path(__file__)")],ns)
        self.assertTrue(ns['safe']())

class ScanFlowTests(unittest.TestCase):
    def assert_scan_from_the_lower_limit(self,run,step=.1):
        self.assertEqual(run.ended,'')
        # One frame per step from the lower limit down to 0.12 degrees short of the upper limit.
        self.assertEqual(len(run.frames),1+math.ceil((TOP+81-.12)/step-1e-9))
        self.assertLess(abs(run.frames[0]-TOP),.12,run.frames[0])
        self.assertLess(abs(run.truth[0]-TOP),.12,run.truth[0])
        self.assertTrue(-81.15<run.pitch<=-80.8+step,run.pitch)
        # The motor is released at the end.
        self.assertEqual((run.axis.stops,run.axis.modes[-1]),(0,0))
    def test_scan(self):
        run=scan()
        self.assert_scan_from_the_lower_limit(run)
        back=[mark for mark in run.marks if mark[1]=='到下限']
        # One continuous move of 17 degrees in under ten seconds, with progress reported on the way.
        self.assertEqual([span for at,span in run.axis.halts if at<=run.returned],[])
        self.assertTrue(1<back[-1][0]-1000<10,back[-1][0]-1000)
        self.assertGreater(len(back),3)
        self.assertTrue(all(.09<p-q<.11 for p,q in zip(run.frames,run.frames[1:])))
        self.assertEqual(max(run.axis.calls,key=abs),25)
        self.assertEqual(run.axis.profile,(15,400,400))
    def test_the_axis_turns_short_at_speed(self):
        # 3 % of the travel was lost over 105 degrees on the rig at 60 rpm: the scan still starts
        # where it was told, and ends where the frames say.
        run=scan(loss=.033)
        self.assert_scan_from_the_lower_limit(run)
    def test_tilt_reading_trails_the_fast_stop(self):
        self.assert_scan_from_the_lower_limit(scan(tau=.5,upset=.6))
    def test_frozen_angle_cannot_carry_the_axis_past_the_limit(self):
        # The frames are labelled with the frozen angle, but where the scan goes is the encoder's say.
        run=scan(frozen=1e9)
        self.assert_scan_from_the_lower_limit(run)
        self.assertLess(abs(run.frames[1]-START),.01,run.frames[1])    # to the IMU's encoding
        self.assertTrue(all(p==run.frames[1] for p in run.frames[1:]),run.frames[1:4])
    def test_driver_faults_during_the_scan(self):
        for faults in (dict(duplicate=500),dict(drop=777),dict(short=300),dict(duplicate=1,drop=600)):
            with self.subTest(faults=faults): self.assert_scan_from_the_lower_limit(scan(**faults))
    def test_operator_stop(self):
        for moment in (0.8,600):
            with self.subTest(at=moment):
                run=scan(stop_at=moment)
                self.assertEqual(run.ended,'operator stop')
                self.assertGreaterEqual(run.axis.stops,1)
                self.assertEqual(run.axis.modes[-1],0)
    def test_starting_past_the_travel_range_moves_nothing(self):
        run=scan(start=31)
        self.assertEqual(run.ended,'travel limit')
        self.assertEqual((run.axis.calls,run.axis.modes),([],[]))
if __name__=='__main__':unittest.main()
