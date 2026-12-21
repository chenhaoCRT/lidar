"""从归档线剖面重建到独立目录，不调用设备。"""
from pathlib import Path
import subprocess, sys, shutil, tempfile
import numpy as np
import cv2

base = Path(__file__).resolve().parent
out = Path(tempfile.mkdtemp(prefix='rebuild_', dir=base))
print(out, flush=True)
for run, profile in [('cloud30_167','profiles_v2.npz'), ('scan05_v2','profiles_v2.npz'), ('cloud18','paired344.npz')]:
    src, dst = base/run, out/run
    dst.mkdir()
    for name in ['reconstruct.py', 'calibration.json', profile]:
        shutil.copyfile(src/name, dst/name)
    subprocess.run([sys.executable, '-B', 'reconstruct.py'], cwd=dst, check=True)
    def read_depth(folder):
        return cv2.imdecode(np.fromfile(str(folder/'depth_mm.png'), np.uint8), -1)
    a,b = read_depth(src),read_depth(dst)
    if a.dtype != np.uint16 or not np.array_equal(a,b):
        raise ValueError(run+' depth mismatch')
    for name in ['scan_18mm.ply','near_2m.ply']:
        def read_cloud(folder):
            head, buf = (folder/name).read_bytes().split(b'end_header\n',1)
            count = int(head.split(b'element vertex ')[1].splitlines()[0])
            pts = np.frombuffer(buf, dtype=[('xyz','<f4',3),('rgb','u1',3)])
            if len(pts)!=count or not np.isfinite(pts['xyz']).all():
                raise ValueError(name)
            return pts
        p,q = read_cloud(src),read_cloud(dst)
        if p.shape!=q.shape or not np.array_equal(p['rgb'],q['rgb']) or not np.allclose(p['xyz'],q['xyz'],rtol=0,atol=0.001):
            raise ValueError(run+' '+name+' mismatch')
        print(run, name, len(p), 'max difference (mm)',np.abs(p['xyz']-q['xyz']).max())
    print(run, a.shape, np.count_nonzero(a), 'depth identical')
