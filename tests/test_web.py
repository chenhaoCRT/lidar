"""Offline: what the console API accepts, without a device. Motion and laser requests need no
confirmation, no camera preview and no keep-alive from the page: a lost connection stops nothing;
the limit moves are named as the page names them."""
import sys,tempfile,threading,time,unittest,contextlib
from pathlib import Path
from unittest.mock import Mock,patch
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'console'),str(root)]
import web
cfg=dict(upper=30,lower=-81,step=.1,exposure=50,gain=60,delay=25,threshold=14,focal=18,baseline=110,offset=-4,near=2000)
idle=dict(age=.5,mode=0,rpy=[0,10,0])    # the axis stands at 10 degrees
class CommandTests(unittest.TestCase):
    def setUp(self):
        stack=contextlib.ExitStack()
        self.addCleanup(stack.close)
        folder=Path(stack.enter_context(tempfile.TemporaryDirectory()))
        stack.enter_context(patch.object(web,'C',folder))
        stack.enter_context(patch.object(web,'telemetry',return_value=idle))
        stack.enter_context(patch.object(web,'start_block',return_value=''))
        self.thread=stack.enter_context(patch.object(threading,'Thread'))
        stack.enter_context(patch.object(web,'preview',Mock(poll=lambda:None)))    # a running preview
        self.addCleanup(setattr,web,'phase','空闲')
        self.addCleanup(setattr,web,'accepted',False)
        (folder/'live.jpg').write_bytes(b'')
    def test_direct_requests(self):
        # top is the upper limit (the smaller angle), bottom the lower limit; a jog is one request.
        for action,delta in [('start',None),('top',None),('bottom',None),('laser',None),('jog',.1),('jog',7.25),('jog',-10)]:
            with self.subTest(action=action,delta=delta):
                web.phase='空闲'
                o=dict(cfg,**({'delta':delta} if delta is not None else {}))
                self.assertEqual(web.command(action,o),{})
                self.thread.assert_called_once()    # and nothing else is asked of the page
                job=self.thread.call_args.kwargs
                self.assertIs(job['target'],web.task)
                self.assertEqual(job['args'],(action,o))
                self.thread.reset_mock()
    def test_laser_needs_no_camera(self):
        web.preview=None                      # no preview running, no frame ever delivered
        (web.C/'live.jpg').unlink()
        self.assertEqual(web.command('laser',cfg),{})
        self.thread.assert_called_once()
    def test_rejected(self):
        for action,o in [('start',dict(cfg,step=1.01)),('jog',dict(cfg,delta=10.01)),('jog',dict(cfg,delta=0)),
                         ('restart',cfg),('top',dict(cfg,lower=9.8)),('bottom',dict(cfg,upper=10.1))]:
            with self.subTest(action=action,o=o),self.assertRaises(ValueError): web.command(action,o)
        for step in (.05,.1,.2,.3,.5,1): self.assertEqual(web.validate(dict(cfg,step=step))['step'],step)
        for step in (.04,1.01,0,None,True):
            with self.subTest(step=step),self.assertRaises(ValueError): web.validate(dict(cfg,step=step))
        self.thread.assert_not_called()
    def test_while_the_manual_laser_is_on(self):
        web.phase='手动激光'
        with self.assertRaises(ValueError): web.command('start',cfg)       # one job at a time
        with self.assertRaises(ValueError): web.command('jog',dict(cfg,delta=.1))
        self.assertEqual(web.command('preview',cfg),{})                   # the camera may be opened
        self.assertEqual(web.command('pause',{}),{})                      # and closed; the laser stays on
        self.thread.assert_not_called()
    def test_a_lost_page_stops_nothing(self):
        # The page has not been heard of for a long while: a scan, a limit move or the laser go on.
        web.phase='扫描中'
        web.accepted=True
        web.last=time.monotonic()-1000
        marker=Mock()
        with patch.object(web,'stop',marker),patch.object(web.time,'sleep',side_effect=RuntimeError('one round')):
            with self.assertRaisesRegex(RuntimeError,'one round'): web.supervise()    # one round of the supervisor
        marker.touch.assert_not_called()
        self.assertEqual((web.phase,web.accepted),('扫描中',True))
if __name__=='__main__':unittest.main()
