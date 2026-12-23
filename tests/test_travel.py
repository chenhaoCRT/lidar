"""Offline: the continuous move (glide) and the scan step (advance) on a simulated axis. No hardware."""
import sys,unittest
from pathlib import Path
from unittest.mock import Mock
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'console'),str(root)]
import travel
from travel import glide,advance,reach,SPEED,CHUNK
from tests.fake_axis import Axis

class GlideTests(unittest.TestCase):
    def glide(self,axis,counts,stopped=lambda:False):
        return glide(axis,counts,stopped,Mock(),None,axis.sleep,axis.clock)
    def test_arrives_in_one_run(self):
        for counts in (5,25,37,250,500,-500,375,-5550):
            with self.subTest(counts=counts):
                a=Axis()
                moved=self.glide(a,counts)
                self.assertAlmostEqual(a.pos,counts,delta=travel.TOL)
                self.assertAlmostEqual(moved*50,counts,delta=travel.TOL)
                self.assertAlmostEqual(sum(a.calls),counts)
                self.assertTrue(all(0<c*(1 if counts>0 else -1)<=CHUNK for c in a.calls))
                self.assertEqual(a.profile,(SPEED,400,400))
                # No emergency stop, and the axis never came to rest on the way.
                self.assertEqual((a.stops,a.rests()),(0,0))
    def test_driver_faults_are_trimmed(self):
        for make in (lambda:Axis(duplicate=1),lambda:Axis(duplicate=3),lambda:Axis(duplicate=20),
                     lambda:Axis(drop=1),lambda:Axis(drop=3),lambda:Axis(short=2),
                     lambda:Axis(duplicate=2,drop=5,short=7)):
            a=make()
            self.glide(a,500)
            self.assertAlmostEqual(a.pos,500,delta=travel.TOL)
            self.assertEqual(a.stops,0)
    def test_imperfect_feedback(self):
        # Readings that toggle by one encoder step, and a serial link up to seven times slower than
        # usual: the move must still arrive exactly and never come to rest on the way.
        for faults in (dict(jitter=True),dict(latency=.06,jitter=True),dict(latency=.08,jitter=True),dict(latency=.12,jitter=True)):
            for counts in (25,500,-5550):
                with self.subTest(faults=faults,counts=counts):
                    a=Axis(**faults)
                    self.assertAlmostEqual(self.glide(a,counts)*50,counts,delta=travel.TOL)
                    self.assertAlmostEqual(a.pos,counts,delta=travel.TOL)
                    self.assertEqual(a.rests(),0)
    def test_operator_stop(self):
        for after in (0,1,10):
            a=Axis()
            with self.assertRaisesRegex(RuntimeError,'operator stop'):
                self.glide(a,500,lambda:len(a.calls)>=after)
            self.assertEqual(a.stops,0)    # glide leaves the stop to its caller
            self.assertTrue(0<=a.pos<=500)
    def test_axis_that_never_moves_times_out(self):
        a=Axis(stuck=True)
        with self.assertRaisesRegex(RuntimeError,'position timeout'): self.glide(a,500)
        # Only the lead is ever outstanding: 2 degrees, i.e. four targets.
        self.assertEqual((len(a.calls),abs(sum(a.calls))),(travel.LEAD//CHUNK,travel.LEAD))
        # four times the travelling time of the distance, plus a fixed allowance
        self.assertLessEqual(a.clock()-1000,5+4*500/(SPEED*6)+1)

class ReachTests(unittest.TestCase):
    # The tilt reading is where the axis really is, in degrees from where it started.
    def reach(self,axis,goal=20,stopped=lambda:False,reading=None):
        return reach(axis,goal,reading or (lambda:axis.true/50),stopped,Mock(),None,axis.sleep,axis.clock)
    def test_reaches_the_tilt_however_short_the_axis_turns(self):
        for loss in (0,.033,.1):
            with self.subTest(loss=loss):
                a=Axis(loss=loss)
                p=self.reach(a)
                self.assertLess(abs(a.true/50-20),travel.NEAR)
                self.assertAlmostEqual(p,a.true/50,delta=1e-9)
                self.assertEqual(a.stops,0)    # a short move is topped up, never cancelled
    def test_already_there_moves_nothing(self):
        a=Axis()
        a.true=20*50
        self.assertEqual((self.reach(a),a.calls),(20,[]))
    def test_a_reading_that_stands_still_is_not_chased(self):
        # A frozen reading would otherwise ask for the same move again and again.
        for frozen in (0,10):
            with self.subTest(frozen=frozen):
                a=Axis()
                self.assertEqual(self.reach(a,reading=lambda:frozen),frozen)
                self.assertAlmostEqual(a.pos,(20-frozen)*50,delta=travel.TOL)    # one move of the first gap, nothing more
    def test_operator_stop(self):
        a=Axis()
        with self.assertRaisesRegex(RuntimeError,'operator stop'): self.reach(a,stopped=lambda:True)
        self.assertEqual(a.calls,[])

class AdvanceTests(unittest.TestCase):
    def step(self,axis,p=20,d=-1,stopped=lambda:False):
        return advance(axis,Mock(return_value=p-.1*d),p,.1,d,stopped,axis.sleep,Mock())
    def test_plain(self):
        a=Axis()
        self.step(a)
        self.assertEqual((a.calls,a.pos),([-5],-5))
    def test_driver_faults_are_trimmed(self):
        for make,call in ((lambda:Axis(duplicate=1),5),(lambda:Axis(drop=1),-5),(lambda:Axis(short=1),-2)):
            a=make()
            self.step(a)
            self.assertEqual(a.calls,[-5,call])
            self.assertAlmostEqual(a.pos,-5)
    def test_reading_says_nothing(self):
        a=Axis()
        real=a.get_position
        a.get_position=lambda:real() if not a.calls else a.pos-999    # unusable reading after the move
        self.step(a)
        self.assertEqual(a.calls,[-5])
    def test_boundary(self):
        a=Axis()
        with self.assertRaisesRegex(RuntimeError,'target boundary'): self.step(a,p=29.94,d=1)
        self.assertEqual(a.calls,[])
    def test_operator_stop(self):
        a=Axis()
        with self.assertRaisesRegex(RuntimeError,'operator stop'): self.step(a,stopped=lambda:True)
        self.assertEqual(a.calls,[])
if __name__=='__main__':unittest.main()
