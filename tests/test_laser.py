import unittest,sys
from unittest.mock import patch
from pathlib import Path
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'console'))
import laser
from laser import align
class LaserTest(unittest.TestCase):
    def setUp(self):
        self.now=0
        self.commands=[]
    def wait(self,dt): self.now+=dt
    def run_light(self,ready):
        align(self.commands.append,ready,lambda:self.now,self.wait)
    def test_not_ready(self):
        with self.assertRaises(RuntimeError): self.run_light(lambda:False)
        self.assertEqual(self.commands,[])
    def test_lost_lease(self):
        self.run_light(lambda:self.now<.1)
        self.assertEqual(self.commands,['ON','OFF'])
    def test_exception(self):
        with self.assertRaises(RuntimeError): self.run_light(Mock(side_effect=[True,True,RuntimeError()]))
        self.assertEqual(self.commands[-1],'OFF')
    def test_stays_on_until_it_is_switched_off(self):
        self.run_light(lambda:self.now<30)    # there is no ten-second limit any more
        self.assertGreater(self.now,29)
        self.assertEqual((self.commands[0],self.commands[-1]),('ON','OFF'))
        self.assertEqual(set(self.commands[1:-1]),{'ON'})
    def test_only_the_stop_marker_ends_the_light(self):
        # Not the page, not the network, not the camera: with no STOP marker the light may stay on.
        for marker in (False,True):
            fake=Mock()
            fake.exists.return_value=marker
            with patch.object(laser,'Path',lambda path:fake): self.assertEqual(laser.permitted(),not marker)
if __name__=='__main__':unittest.main()
