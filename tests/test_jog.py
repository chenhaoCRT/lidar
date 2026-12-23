import sys,unittest
from pathlib import Path
from unittest.mock import Mock
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'console'),str(root)]
from instruments import jog,target,frame,angle
from travel import SPEED
from tests.fake_axis import Axis

class JogTests(unittest.TestCase):
    def test_bounds(self):
        cfg=dict(upper=30,lower=-81)
        for p,d in [(29.9,.1),(-80.95,-.1),(0,10.01),(0,.09),(0,0),(0,None),(0,True)]:
            with self.assertRaises(ValueError):target(dict(cfg,delta=d),p)
        for p,d in [(29.9,-10),(29.9,-.1),(-80.95,10),(-80.95,.1),(0,10),(0,-10),(0,.1),(0,-.1)]:
            self.assertAlmostEqual(target(dict(cfg,delta=d),p),p+d)
    def test_angle(self):
        for delta in (.1,.11,.13,.99,1.25,7.25,7.31,9.99,10,-10,-.37):
            self.assertEqual(angle(delta),delta)
        self.assertEqual((angle(7.2549),angle(-7.2551),angle(9.999)),(7.25,-7.26,10))
        self.assertEqual((angle(10),angle(-10)),(10,-10))
        for bad in (.01,.09,10.01,0,None,True,'1',float('nan'),float('inf')):
            with self.assertRaises(ValueError):angle(bad)
    def test_one_continuous_move(self):
        for delta in (.1,.5,7.25,-10):
            with self.subTest(delta=delta):
                a=Axis()
                jog(a,dict(delta=delta),lambda:False,lambda:a.true/50,Mock(),1,0,a.sleep,a.clock)
                self.assertAlmostEqual(a.pos,angle(delta)*50,delta=.75)
                self.assertAlmostEqual(a.true/50,angle(delta),delta=.05)    # where the axis really is
                self.assertEqual(a.modes,[1,0])
                self.assertEqual(a.profile,(SPEED,400,400))
                # No emergency stop, and the axis never came to rest on the way.
                self.assertEqual((a.stops,a.rests()),(0,0))
    def test_driver_fault_does_not_stop_it(self):
        a=Axis(duplicate=2)
        jog(a,dict(delta=4),lambda:False,lambda:a.true/50,Mock(),1,0,a.sleep,a.clock)
        self.assertAlmostEqual(a.pos,200,delta=.75)
        self.assertEqual((a.stops,a.modes),(0,[1,0]))
    def test_short_turn_is_topped_up(self):
        # At speed the axis turns less than the encoder counts (3 % seen on the rig): one more move.
        for delta in (.5,10):
            with self.subTest(delta=delta):
                a=Axis(loss=.033); trace=Mock()
                jog(a,dict(delta=delta),lambda:False,lambda:a.true/50,trace,1,0,a.sleep,a.clock)
                self.assertAlmostEqual(a.true/50,angle(delta),delta=.2)
                self.assertEqual([c.args[0] for c in trace.call_args_list].count('glide'),2 if delta>.2/.033 else 1)
    def test_operator_stop(self):
        a=Axis()
        with self.assertRaisesRegex(RuntimeError,'operator stop'):
            jog(a,dict(delta=4),lambda:True,lambda:a.true/50,Mock(),1,0,a.sleep,a.clock)
        self.assertEqual((a.stops,a.modes,a.calls),(1,[1,0],[]))
    def test_driver_fault_is_reported(self):
        a=Axis(stuck=True)
        with self.assertRaisesRegex(RuntimeError,'position timeout'):
            jog(a,dict(delta=4),lambda:False,lambda:a.true/50,Mock(),1,0,a.sleep,a.clock)
        self.assertEqual((a.stops,a.modes),(1,[1,0]))
    def test_checksum(self):
        self.assertIsNone(frame(bytes(10)))
        self.assertEqual(frame(bytes.fromhex('52000000000000f308a2')),(0,0,0))
if __name__=='__main__':unittest.main()
