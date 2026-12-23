"""Run the console page in the board's own Firefox, headless, against a mock API: no network, no
hardware. Covers the camera view selector (关激光 / 开激光 / 两图之差), which request each limit button sends,
and that the laser can be switched on with the preview off.

    python tests/page_firefox.py [page.html]

The page defaults to console/index.html; pass a build output to try it before it is installed.

Prints one line per situation and exits with status 1 when one of them fails."""
import json,os,re,shutil,socket,subprocess,sys,tempfile,threading,time
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import numpy as np
import cv2

ROOT=Path(__file__).resolve().parents[1]
PORT=18797    # nothing to do with the console's own 18762

class Mock:
    def __init__(self,html):
        # Script errors and thrown promises are collected so that nothing fails silently.
        watch=b'<script>window.__errors=[];addEventListener("error",e=>__errors.push(String(e.message||e)));'
        watch+=b'addEventListener("unhandledrejection",e=>__errors.push("rejection: "+String(e.reason&&e.reason.message||e.reason)));</script>'
        self.html=html.replace(b'<script>',watch+b'<script>',1)
        self.lock=threading.Lock()
        self.gets=[]
        self.posts=[]
        self.state=dict(phase='空闲',blocked='',runs=[],done=[],count=0,live=True,age=.2,laser=False,note='',free=10,
                        pitch=None,name='',sensor=None,progress=None,manualLight=False,onAge=None,offAge=None)

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*arg): pass
    def reply(self,data,mime):
        self.send_response(200)
        self.send_header('Content-Type',mime)
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        self.wfile.write(data)
    def do_GET(self):
        mock=self.server.mock
        p=self.path.split('?')[0]
        with mock.lock: mock.gets.append(p)
        if p in ('/scan','/scan/'): return self.reply(mock.html,'text/html; charset=utf-8')
        if p=='/scan/state':
            with mock.lock: return self.reply(json.dumps(dict(mock.state)).encode(),'application/json')
        name=p.split('/')[-1]
        if p in ('/scan/live.jpg','/scan/live_on.jpg','/scan/live_off.jpg'):
            # While the laser is on, what the camera sees is the laser-on picture.
            if name=='live.jpg' and mock.state['laser'] is True: name='live_on.jpg'
            return self.reply(self.server.pictures[name],'image/jpeg')
        self.reply(b'{}','application/json')
    def do_POST(self):
        mock=self.server.mock
        body=json.loads(self.rfile.read(int(self.headers.get('Content-Length',0))) or b'{}')
        action=self.path.rsplit('/',1)[1]
        with mock.lock:
            mock.posts.append((action,body))
            if action=='preview': mock.state.update(live=True,age=.2)
        self.reply(json.dumps(dict(token='mock')).encode(),'application/json')

class Marionette:
    """Just enough of Firefox's remote protocol: TCP, length-prefixed JSON messages."""
    def __init__(self,port):
        self.sock=socket.create_connection(('127.0.0.1',port),timeout=60)
        self.sock.settimeout(60)
        self.buf=b''
        self.id=0
        self.greeting=self.recv()
    def recv(self):
        while b':' not in self.buf:
            chunk=self.sock.recv(65536)
            if not chunk: raise ConnectionError('marionette closed')
            self.buf+=chunk
        head,self.buf=self.buf.split(b':',1)
        n=int(head)
        while len(self.buf)<n:
            chunk=self.sock.recv(65536)
            if not chunk: raise ConnectionError('marionette closed')
            self.buf+=chunk
        body,self.buf=self.buf[:n],self.buf[n:]
        return json.loads(body)
    def send(self,name,params=None):
        self.id+=1
        raw=json.dumps([0,self.id,name,params or {}]).encode()
        self.sock.sendall(str(len(raw)).encode()+b':'+raw)
        while True:
            message=self.recv()
            if message[0]==1 and message[1]==self.id:
                if message[2]: raise RuntimeError('%s -> %s'%(name,message[2]))
                return message[3]

def pictures():
    """JPEG frames as the console publishes them: the camera with the laser off, with a bright laser
    line, and the laser-off frame kept for comparison."""
    gray=np.full((662,876,3),60,np.uint8)
    on=gray.copy()
    on[300:340,100:700]=250
    return {name:cv2.imencode('.jpg',image)[1].tobytes() for name,image in
            (('live.jpg',gray),('live_on.jpg',on),('live_off.jpg',gray.copy()))}

def run():
    server=ThreadingHTTPServer(('127.0.0.1',PORT),Handler)
    server.mock=Mock(Path(sys.argv[1] if len(sys.argv)>1 else ROOT/'console/index.html').read_bytes())
    server.pictures=pictures()
    threading.Thread(target=server.serve_forever,daemon=True).start()
    work=Path(tempfile.mkdtemp(prefix='page-firefox-'))
    profile=work/'profile'
    profile.mkdir()
    (profile/'user.js').write_text(''.join('user_pref("%s", %s);\n'%(k,v) for k,v in [
        ('marionette.port','2831'),('browser.shell.checkDefaultBrowser','false'),('browser.startup.page','0'),
        ('app.update.enabled','false'),('datareporting.policy.dataSubmissionEnabled','false'),
        ('toolkit.telemetry.reportingpolicy.firstRun','false')]))
    browser=subprocess.Popen(['firefox','--no-remote','--profile',str(profile),'--marionette','about:blank'],
                             stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,env=dict(os.environ,MOZ_HEADLESS='1'),
                             start_new_session=True)
    failed=0
    try:
        m=None
        for _ in range(240):
            try:
                m=Marionette(2831)
                break
            except OSError: time.sleep(1)
        assert m,'Firefox did not start'
        m.send('WebDriver:NewSession',dict(capabilities={}))
        m.send('WebDriver:SetTimeouts',dict(script=60000,pageLoad=120000,implicit=0))
        m.send('WebDriver:Navigate',dict(url='http://127.0.0.1:%d/scan'%PORT))
        def js(source):
            # The protocol wants a function body; accept "...=>..." sources as well.
            if re.match(r"(?:\(\s*\)|[A-Za-z_$][\w$]*)\s*=>",source): source="return ("+source+").apply(null,arguments)"
            value=m.send('WebDriver:ExecuteScript',dict(script=source,args=[],newSandbox=False,sandbox=None))
            return value.get('value') if isinstance(value,dict) and set(value)=={'value'} else value
        def until(source,timeout=40):
            end=time.monotonic()+timeout
            while time.monotonic()<end:
                try:
                    if js(source): return True
                except RuntimeError: pass    # an element that is not there yet
                time.sleep(.1)
            return False
        def asked(*names,since):
            with server.mock.lock: return all(any(p.endswith('/'+n) for p in server.mock.gets[since:]) for n in names)
        def choose(name):
            js("()=>{const p=document.getElementById('picture');p.value='%s';p.dispatchEvent(new Event('change'))}"%name)
        def step(title,ok):
            nonlocal failed
            failed+=not ok
            with server.mock.lock: names=sorted({p.split('/')[-1] for p in server.mock.gets if p.endswith('.jpg')})
            panel=js("()=>({picture:document.getElementById('picture').value,pictureShown:!document.getElementById('cam').hidden,"
                     "differenceShown:!document.getElementById('diff').hidden,tag:document.getElementById('tag').textContent})")
            print(('  ok   ' if ok else '  FAIL ')+title+' | '+json.dumps(panel,ensure_ascii=False)
                  +' | pictures asked: '+','.join(names),flush=True)
        cam='document.getElementById("cam")'
        diff='document.getElementById("diff")'
        tag=lambda text:'document.getElementById("tag").textContent.includes(%s)'%json.dumps(text)
        line_drawn="()=>{const c=%s;if(c.hidden)return false;const d=c.getContext('2d').getImageData(0,0,c.width,c.height).data;"\
                   "let n=0;for(let i=3;i<d.length;i+=4)if(d[i]>0&&d[i-1]>40)n++;return n>5000}"%diff
        until("()=>document.readyState==='complete'&&!!document.getElementById('start')",90)
        step('laser off: the live stream is the picture',
             until("()=>document.getElementById('picture').value==='off'&&!%s.hidden&&%s.hidden"%(cam,diff)))
        server.mock.state.update(laser=True,manualLight=True,offAge=.5); mark=len(server.mock.gets); choose('diff')
        step('laser on, 两图之差: the live stream minus the laser-off frame',
             until("()=>!%s.hidden"%diff) and js(line_drawn) and until("()=>%s.hidden"%cam)
             and asked('live.jpg','live_off.jpg',since=mark))
        server.mock.state.update(laser=False,manualLight=False,onAge=2,offAge=12); mark=len(server.mock.gets); choose('on')
        step('laser switched off, 开激光: the last laser-on frame',
             until("()=>!%s.hidden&&%s.hidden&&%s"%(cam,diff,tag('开激光'))) and asked('live_on.jpg',since=mark))
        mark=len(server.mock.gets); choose('off')
        step('关激光: the live stream again',
             until("()=>!%s.hidden&&%s.hidden&&%s"%(cam,diff,tag('关激光'))) and asked('live.jpg',since=mark))
        mark=len(server.mock.gets); choose('diff')
        step('两图之差 of the last pair',until("()=>!%s.hidden"%diff) and asked('live_on.jpg','live_off.jpg',since=mark))
        server.mock.state.update(onAge=None,offAge=None,live=False,age=None)
        step('nothing to subtract yet: no picture, and the tag says why',
             until("()=>%s.hidden&&%s.hidden&&%s"%(cam,diff,tag('开一次激光后可得'))))
        mark=len(server.mock.gets)
        server.mock.state.update(phase='扫描中',live=True,age=.2,count=5,onAge=.3); choose('on')
        step('during a scan, 开激光: the laser-on frame of the current step',
             until("()=>!%s.hidden&&%s.hidden&&%s"%(cam,diff,tag('测量'))) and asked('live_on.jpg',since=mark))
        # Which request each button sends, and under which name each setting travels.
        server.mock.state.update(phase='空闲',live=False,age=None,laser=False,manualLight=False,onAge=None,offAge=None,count=0)
        def wait_for(what,timeout=30):
            end=time.monotonic()+timeout
            while time.monotonic()<end:
                if what(): return True
                time.sleep(.05)
            return False
        def posted(action,since):
            with server.mock.lock: return [body for name,body in server.mock.posts[since:] if name==action]
        def field(label):
            return js("()=>{const l=[...document.querySelectorAll('#range label')].find(x=>x.firstChild.textContent.startsWith(%s));return l.querySelector('input').value}"%json.dumps(label))
        upper_limit,lower_limit=field('上限'),field('下限')
        click=lambda id:js("()=>document.getElementById('%s').click()"%id)
        until("()=>!document.getElementById('toUpper').disabled&&!document.getElementById('toLower').disabled")    # once the page has polled
        mark=len(server.mock.posts); click('toUpper'); wait_for(lambda:len(server.mock.posts)>mark)
        sent=posted('top',mark)
        step('↑ 直达上限 sends the job named top, carrying 上限 as "lower" and 下限 as "upper"',
             len(sent)==1 and sent[0]['lower']==float(upper_limit) and sent[0]['upper']==float(lower_limit))
        until("()=>!document.getElementById('toLower').disabled")    # the page lets go of it after its next poll
        mark=len(server.mock.posts); click('toLower'); wait_for(lambda:len(server.mock.posts)>mark)
        sent=posted('bottom',mark)
        step('↓ 直达下限 sends the job named bottom',len(sent)==1 and sent[0]['upper']==float(lower_limit))
        until("()=>!document.getElementById('lightOn').disabled")
        mark=len(server.mock.posts); click('lightOn'); wait_for(lambda:len(server.mock.posts)>=mark+2)
        names=[name for name,body in server.mock.posts[mark:]]
        step('开启激光 with the preview off: the preview is started first, then the laser',names[:2]==['preview','laser'])
        errors=js("()=>__errors")
        failed+=bool(errors)
        print(('  ok   ' if not errors else '  FAIL ')+'no script errors'+('' if not errors else ' | '+json.dumps(errors,ensure_ascii=False)))
        m.send('WebDriver:DeleteSession',dict(flags=['eForceQuit']))
    finally:
        server.shutdown()
        try: browser.wait(20)
        except subprocess.TimeoutExpired: browser.kill()
        shutil.rmtree(work,ignore_errors=True)
    print('RESULT:','ALL PASSED' if not failed else '%d FAILED'%failed)
    return 1 if failed else 0

if __name__=='__main__': sys.exit(run())
