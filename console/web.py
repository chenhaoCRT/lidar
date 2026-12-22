import json,os,sys,time,threading,subprocess as sp,shutil,re,fcntl,secrets
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from params import validate
C=Path('console')
stop=Path('laser_v1/STOP')
pause=C/'pause'
lease=C/'lease'
cur=C/'current'
lock=threading.RLock()
phase='空闲'
note=''
preview=None
seen=0
owner=None
last=0
selected=''
def runs():
    return sorted([d.name for d in Path('captures').glob('scan01_*') if re.fullmatch(r'scan01_\d{8}_\d{6}',d.name) and (d/'lines.npz').exists() and not d.is_symlink()],reverse=True)
def active():
    return sp.run(['systemctl','is-active','--quiet','scan-motion']).returncode==0
def logrun(args):
    with open(C/'task.log','wb') as f:
        sp.run(args,stdout=f,stderr=sp.STDOUT,check=True)
def end_preview():
    global preview
    pause.touch()
    if preview:
        preview.wait(6)
        preview=None
def supervise():
    global preview,note
    while True:
        with lock:
            if owner and time.monotonic()-last>12:
                stop.touch()
                note='控制连接超时，已请求停止'
            if preview and preview.poll()!=None:
                note='相机预览退出，请检查占用'
                preview=None
            if preview and time.monotonic()-seen>8:
                try: end_preview()
                except Exception: pass
        time.sleep(.5)
def task(action,o):
    global phase,note,owner
    armed=False
    try:
        end_preview()
        if action=='compute':
            logrun([sys.executable,'console/compute.py','captures/'+selected,json.dumps(o)])
            note='计算完成 · '+selected
            return
        with open('laser_v1/.manual_scan.lock','a') as guard:
            fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
            for unit in ['lidar-manual','lidar-scan01-1222','scan-motion']:
                if sp.check_output(['systemctl','show','-p','ActiveState','--value',unit]).strip() not in (b'inactive',b'failed'): raise ValueError('设备忙')
            pin=Path('/sys/class/gpio/gpio84')
            if (pin/'value').read_text().strip()!='1' or (pin/'direction').read_text().strip()!='out': raise ValueError('GPIO84 未安全初始化')
            if shutil.disk_usage('.').free<5700000000: raise ValueError('剩余空间不足')
            if not all(Path('/dev/'+s).is_char_device() for s in ('ttyIMU','ttyLIDARMOTOR')): raise ValueError('串口未就绪')
            with lock:
                if not owner or time.monotonic()-last>10: raise ValueError('已取消')
                if stop.is_symlink() or not stop.is_file() or stop.stat().st_size: raise ValueError('STOP 异常')
                (C/'job.json').write_text(json.dumps(o))
                cur.unlink(missing_ok=True)
                lease.touch()
                stop.rename(stop.with_name('STOP.web.'+str(time.time_ns())))
                armed=True
                logrun(['sudo','-n','/usr/bin/systemctl','start','scan-motion.service'])
                phase='扫描中'
            while active(): time.sleep(.6)
            result=sp.check_output(['systemctl','show','-p','Result','--value','scan-motion']).strip()
            note='已停止' if stop.exists() else ('扫描完成' if result==b'success' else '扫描异常，请检查设备日志')
    except Exception as e:
        note='操作失败 · '+(str(e) if isinstance(e,(ValueError,OSError)) else '请检查 task.log 和设备状态')
    finally:
        if armed: stop.touch()
        with lock:
            phase='空闲'
            owner=None
def command(a,o):
    global phase,note,owner,last,preview,seen,selected
    with lock:
        if a=='stop':
            if phase in ('准备中','扫描中','停止中'):
                stop.touch()
                owner=None
                phase='停止中'
            else: pause.touch()
            return {}
        if a=='beat':
            if owner and secrets.compare_digest(owner,str(o.get('token',''))):
                last=time.monotonic()
                lease.touch()
            return {}
        if phase!='空闲': raise ValueError('任务进行中')
        validate(o)
        if a=='preview':
            seen=time.monotonic()
            tmp=C/'preview.tmp'
            tmp.write_text(json.dumps([o['gain'],o['exposure']]))
            tmp.replace(C/'preview.json')
            if not preview:
                pause.unlink(missing_ok=True)
                preview=sp.Popen([sys.executable,'console/live.py'])
                note=''
            return {}
        if a=='compute':
            selected=o.get('run')
            if selected not in runs(): raise ValueError('请选择已完成的扫描')
            phase='计算中'
        elif a=='start' and o.get('safe') is True:
            owner=secrets.token_hex(24)
            last=time.monotonic()
            phase='准备中'
        else: raise ValueError('未确认安全')
        note=''
        threading.Thread(target=task,args=(a,o),daemon=True).start()
        return dict(token=owner)
def status():
    global seen
    seen=time.monotonic()
    name=cur.read_text().strip() if cur.exists() else ''
    folder=Path('captures')/name
    pairs=folder/'pairs.csv'
    rows=pairs.read_text().splitlines()[1:] if name and pairs.exists() else []
    image=C/'live.jpg'
    files=runs()
    return dict(phase=phase,note=note,live=bool(preview),age=round(time.time()-image.stat().st_mtime,1) if image.exists() else None,free=round(shutil.disk_usage('.').free/2**30,1),runs=files,done=[r for r in files if (Path('captures')/r/'web_result/report.json').exists()],count=len(rows),pitch=round(float(rows[-1].split(',')[1])-496*180/32768,2) if rows and len(rows[-1].split(','))==5 else None,name=name)
class Handler(BaseHTTPRequestHandler):
    def send(self,data,mime='application/json',code=200):
        if isinstance(data,dict): data=json.dumps(data).encode()
        self.send_response(code)
        self.send_header('Content-Type',mime)
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        self.wfile.write(data)
    def do_GET(self):
        p=self.path.split('?')[0]
        if p in ('/scan','/scan/'): return self.send((C/'index.html').read_bytes(),'text/html; charset=utf-8')
        if p=='/scan/state': return self.send(status())
        if p=='/scan/live.jpg' and (C/'live.jpg').exists(): return self.send((C/'live.jpg').read_bytes(),'image/jpeg')
        fields=p.split('/')
        if len(fields)==4 and fields[1]=='scan' and fields[2] in runs() and fields[3] in ('cloud.ply','near.ply','depth_mm.png','preview.png','angles.csv','report.json'):
            f=Path('captures')/fields[2]/'web_result'/fields[3]
            if f.is_file() and not f.is_symlink(): return self.send(f.read_bytes(),'image/png' if f.suffix=='.png' else 'application/octet-stream')
        self.send_error(404)
    def do_POST(self):
        if self.headers.get('Origin')!='https://robot.utell.asia' or self.headers.get('X-Scan')!='1': return self.send_error(403)
        try:
            n=int(self.headers.get('Content-Length',0))
            if not 0<n<=4096: raise ValueError('请求过长')
            o=json.loads(self.rfile.read(n))
            if not isinstance(o,dict): raise ValueError('格式错误')
            self.send(command(self.path.removeprefix('/scan/'),o))
        except (ValueError,TypeError,OSError) as e: self.send(dict(error=str(e)),code=400)
if __name__=='__main__':
    threading.Thread(target=supervise,daemon=True).start()
    ThreadingHTTPServer(('127.0.0.1',18762),Handler).serve_forever()
