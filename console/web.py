import json,os,sys,time,threading,subprocess as sp,shutil,re,fcntl
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from params import validate
sys.path.insert(0,str(Path.cwd()))
from instruments import telemetry,read_idle,target
from laser import age,gpio
serial_lock=threading.Lock()
def observe():
    while True:
        time.sleep(.9)
        if phase!='空闲' or time.monotonic()-seen>4: continue
        try:
            with serial_lock,open('laser_v1/.manual_scan.lock','a') as guard:
                if phase!='空闲' or not stop.is_file(): continue
                fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
                read_idle()
        except Exception as err:
            print('telemetry:',err,flush=True)
            time.sleep(2)
C=Path('console')
stop=Path('laser_v1/STOP')
pause=C/'pause'
cur=C/'current'
lock=threading.RLock()
phase='空闲'
note=''
preview=None
seen=0
accepted=False    # a job was requested and not stopped. There is no lease on purpose: a lost
                 # page or a dropped network must not stop anything (user decision 2026-12-23).
last=0
selected=''
operation=''
requested=0
started=0
finished=0
def start_block():
    if not Path('/dev/ttyLIDARMOTOR').is_char_device(): return '电机串口离线'
    if not Path('/dev/ttyIMU').is_char_device(): return 'IMU 串口离线'
    t=telemetry()
    if not t or t['age']>3: return '正在等待最新姿态'
    if t['mode']!=0: return '电机未空闲或无反馈'
    if not stop.is_file() or stop.is_symlink() or stop.stat().st_size: return 'STOP 标记异常'
    pin=Path('/sys/class/gpio/gpio84')
    try:
        if (pin/'direction').read_text().strip()!='out' or (pin/'value').read_text().strip()!='1':
            return '激光继电器尚未确认关闭'
    except OSError: return 'GPIO84 未初始化'
    if shutil.disk_usage('.').free<5700000000: return '磁盘空间不足'
    return ''
def progress():
    if operation in ('start','top','bottom') and not finished:
        try:
            step=json.loads((C/'stage.json').read_text())
            if 'percent' in step:return step
        except (OSError,ValueError):pass
    if operation in ('top','bottom'):
        return dict(label=note if finished else '定位准备',percent=100 if finished else 0)
    if operation=='compute':
        try: return json.loads((C/'compute-progress.json').read_text())
        except (OSError,ValueError): return dict(percent=0,label='准备计算')
    if operation!='start': return None
    try:
        if not started: raise ValueError()
        path=Path('captures')/cur.read_text().strip()
        cfg=json.loads((path/'settings.json').read_text())
        rows=(path/'pairs.csv').read_text().splitlines()[1:]
        if not rows: raise ValueError()
        pitch=float(rows[-1].split(',')[1])-496*180/32768
        fraction=(cfg['upper']-pitch)/(cfg['upper']-cfg['lower'])
        eta=max(0,round((time.monotonic()-started)*(1-fraction)/fraction)) if .02<fraction<1 and not finished else None
        complete=finished and note=='扫描完成'
        return dict(percent=100 if complete else min(99.9,max(0,round(100*fraction,1))),label=('已完成' if complete else '已结束') if finished else '采集中',eta=eta,count=len(rows))
    except (ValueError,OSError,IndexError,KeyError): return dict(percent=0,label='结束' if finished else '准备 / 定位中')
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
def open_preview():
    with open(C/'preview.log','ab') as log:
        return sp.Popen([sys.executable,'-Bu','console/live.py'],stdout=log,stderr=sp.STDOUT)
preview_retry=0
def supervise():
    global preview,note,preview_retry
    while True:
        with lock:
            if preview and preview.poll()!=None:
                failed=preview.returncode or not pause.exists()
                if failed:
                    note='相机预览异常退出，代码 '+str(preview.returncode)
                preview=None
                if failed and phase=='空闲' and not pause.exists() and time.monotonic()-seen<4 and preview_retry<2:
                    preview_retry+=1
                    preview=open_preview()
                    note='预览重连 '+str(preview_retry)+'/2'
            if preview and age(C/'live.jpg')<1 and note.startswith('预览重连'):note=''
            if preview and time.monotonic()-seen>8:
                try: end_preview()
                except Exception: pass
        time.sleep(.5)
def snapshot(name):
    """Keep a copy of the newest camera frame; live.py replaces the file in one step."""
    try:
        (C/(name+'.tmp.jpg')).write_bytes((C/'live.jpg').read_bytes())
        (C/(name+'.tmp.jpg')).replace(C/(name+'.jpg'))
    except OSError: pass

def fresh(name):
    """Age in seconds of a camera frame file, or None when there is none."""
    value=age(C/(name+'.jpg'))
    return None if value==float('inf') else round(value,1)

def task(action,o):
    global phase,note,accepted,started,finished
    armed=False
    try:
        if action not in ('jog','top','bottom','laser'): end_preview()
        if action=='compute':
            logrun([sys.executable,'console/compute.py','captures/'+selected,json.dumps(o)])
            note='计算完成 · '+selected
            return
        with serial_lock,open('laser_v1/.manual_scan.lock','a') as guard:
            fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
            for unit in ['lidar-manual','lidar-scan01-1222','scan-motion']:
                if sp.check_output(['systemctl','show','-p','ActiveState','--value',unit]).strip() not in (b'inactive',b'failed'): raise ValueError('设备忙')
            pin=Path('/sys/class/gpio/gpio84')
            if (pin/'value').read_text().strip()!='1' or (pin/'direction').read_text().strip()!='out': raise ValueError('GPIO84 未安全初始化')
            if shutil.disk_usage('.').free<5700000000: raise ValueError('剩余空间不足')
            if not all(Path('/dev/'+s).is_char_device() for s in ('ttyIMU','ttyLIDARMOTOR')): raise ValueError('串口未就绪')
            with lock:
                if not accepted or time.monotonic()-last>10: raise ValueError('已取消')
                if stop.is_symlink() or not stop.is_file() or stop.stat().st_size: raise ValueError('STOP 异常')
                (C/'job.json').write_text(json.dumps(dict(o,operation=action,issued=time.time())))
                if action=='laser':
                    # The laser-off frame the laser-on frames are compared with. Only a live camera can
                    # supply one; a stale picture is no reference.
                    (C/'live_on.jpg').unlink(missing_ok=True)
                    if age(C/'live.jpg')<2.5: snapshot('live_off')
                    else: (C/'live_off.jpg').unlink(missing_ok=True)
                if action=='start':
                    cur.unlink(missing_ok=True)
                    started=time.monotonic()
                    (C/'depth.jpg').unlink(missing_ok=True)
                    for name in ('live_on.jpg','live_off.jpg'): (C/name).unlink(missing_ok=True)
                stop.rename(stop.with_name('STOP.web.'+str(time.time_ns())))
                armed=True
                logrun(['sudo','-n','/usr/bin/systemctl','start','scan-motion.service'])
                phase={'jog':'点动中','top':'上限定位中','bottom':'下限定位中','start':'扫描中','laser':'手动激光'}[action]
            while active():
                # While the relay reads on, keep the newest laser-on frame for the camera view.
                if action=='laser' and gpio() is True: snapshot('live_on')
                time.sleep(.25 if action=='laser' else .6)
            result=sp.check_output(['systemctl','show','-p','Result','--value','scan-motion']).strip()
            note='已停止' if stop.exists() else ({'jog':'点动完成','top':'上限到位','bottom':'下限到位','start':'扫描完成','laser':'手动激光'}[action] if result==b'success' else '运动异常，请检查设备日志')
            if action=='laser':
                note='激光已关闭' if gpio() is False else '请现场断电检查激光'
            elif result!=b'success' and not stop.exists():
                try:
                    log=C/'jog.log' if action!='start' else Path('captures')/cur.read_text().strip()/'diagnostic.log'
                    line=log.read_text().splitlines()[-1]
                    if 'Error:' in line: note='运动异常 · '+line[:160]
                except (OSError,IndexError):pass
    except Exception as e:
        note='操作失败 · '+(str(e) if isinstance(e,(ValueError,OSError)) else type(e).__name__+' '+str(e))[:200]
    finally:
        if armed: stop.touch()
        with lock:
            finished=time.monotonic()
            phase='空闲'
            accepted=False
def command(a,o):
    global requested,preview_retry
    global phase,note,accepted,last,preview,seen,selected,operation,started,finished
    with lock:
        if a in ('stop','laser-off'):
            if phase in ('准备中','扫描中','点动中','上限定位中','下限定位中','手动激光','停止中'):
                stop.touch()
                accepted=False
                phase='停止中'
            elif a=='stop': pause.touch()
            elif gpio() is not False: raise ValueError('无法确认关闭，请现场断电检查')
            return {}
        if a=='pause':
            # Close the camera preview only; with the manual laser on, the laser stays on.
            pause.touch()
            return {}
        # The camera is not used by the manual laser, so its picture may be switched on meanwhile.
        if phase!='空闲' and not (a=='preview' and phase=='手动激光'): raise ValueError('任务进行中')
        validate(o)
        if a=='preview':
            seen=time.monotonic()
            tmp=C/'preview.tmp'
            tmp.write_text(json.dumps([o['gain'],o['exposure']]))
            tmp.replace(C/'preview.json')
            if not preview:
                pause.unlink(missing_ok=True)
                preview_retry=0
                preview=open_preview()
                note=''
            return {}
        if a=='compute':
            selected=o.get('run')
            if selected not in runs(): raise ValueError('请选择已完成的扫描')
            phase='计算中'
        elif a in ('start','jog','top','bottom','laser'):
            if a in ('start','top','bottom','laser'):
                reason=start_block()
                if reason: raise ValueError(reason)
                t=telemetry()
                if not t or not -81.9<t['rpy'][1]<=30.5: raise ValueError('当前倾角超出行程范围')
                # The actions are named as the page names them. 上限 is where the angle is smallest on
                # this rig and 下限 where it is largest; the settings keep their numeric names.
                if a=='top' and not o['lower']+.22<t['rpy'][1]: raise ValueError('当前位置已到上限')
                if a=='bottom' and not t['rpy'][1]<o['upper']-.22: raise ValueError('当前位置已到下限')
            if a=='jog':
                t=telemetry()
                if not t or t['age']>3 or t['mode']!=0: raise ValueError('等待电机空闲和新鲜姿态')
                target(o,t['rpy'][1])
            (C/'stage.json').unlink(missing_ok=True)
            accepted=True
            last=time.monotonic()
            phase='准备中'
        else: raise ValueError('未知操作')
        operation=a
        requested=time.monotonic()
        started=finished=0
        if a=='compute': (C/'compute-progress.json').unlink(missing_ok=True)
        note=''
        threading.Thread(target=task,args=(a,o),daemon=True).start()
        return {}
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
        if p=='/scan/state':
            with lock:
                data=dict(status(),sensor=telemetry(),progress=progress(),depth=phase=='扫描中' and (C/'depth.jpg').exists(),
                          blocked=start_block() if phase=='空闲' else '')
                if operation in ('start','top','bottom'):
                    try: data['stage']=json.loads((C/'stage.json').read_text())
                    except (OSError,ValueError): pass
                    data['elapsed']=round((finished or time.monotonic())-requested)
                if phase=='扫描中': data['live']=True
                data['laser']=gpio()
                data['manualLight']=operation=='laser' and phase in ('准备中','手动激光','停止中')
                data['onAge'],data['offAge']=fresh('live_on'),fresh('live_off')
            return self.send(data)
        if p=='/scan/depth.jpg' and (C/'depth.jpg').exists():
            return self.send((C/'depth.jpg').read_bytes(),'image/jpeg')
        if p.startswith('/scan/live') and p.endswith('.jpg') and (C/p.rsplit('/',1)[1]).is_file():
            return self.send((C/p.rsplit('/',1)[1]).read_bytes(),'image/jpeg')
        fields=p.split('/')
        if len(fields)==4 and fields[1]=='scan' and fields[2] in runs() and fields[3]=='depth.bin':
            import cv2
            mm=cv2.imread(str(Path('captures')/fields[2]/'web_result/depth_mm.png'),-1)
            if mm is None or mm.ndim!=2 or mm.shape[1]!=1164: return self.send_error(404)
            return self.send(mm[::-1].astype('<u2').tobytes(),'application/octet-stream')
        if len(fields)==4 and fields[1]=='scan' and fields[2] in runs() and fields[3] in ('cloud.ply','near.ply','depth.png','depth_mm.png','preview.png','angles.csv','report.json'):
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
    threading.Thread(target=observe,daemon=True).start()
    threading.Thread(target=supervise,daemon=True).start()
    ThreadingHTTPServer(('127.0.0.1',18762),Handler).serve_forever()
