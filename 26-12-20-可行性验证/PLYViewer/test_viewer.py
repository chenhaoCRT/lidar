import os
os.environ['QT_QPA_PLATFORM']='offscreen'
from viewer import *
from PyQt5.QtTest import QTest
from PyQt5.QtCore import QPoint
import tempfile,struct
os.chdir(Path(__file__).resolve().parent)
app=QApplication([])
w=Viewer();w.show()
app.processEvents()
for path in Path('..').rglob('*.ply'):
    w.open(path)
    app.processEvents()
    print(path,len(w.s.xyz),flush=True)
    assert w.s.cache is not None
    for mode in [1,2]:
        w.setmode(mode)
        app.processEvents()
        assert np.max(w.s.hit)>=0
with tempfile.TemporaryDirectory() as tmp:
    p=Path(tmp)/'测试.ply'
    for fmt in ['ascii','binary_big_endian','binary_little_endian']:
        head=('ply\nformat '+fmt+' 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n').encode()
        p.write_bytes(head+(b'0 0 0\n3 4 0\n0 0 4\n3 0 1 2\n' if fmt=='ascii' else struct.pack(('>' if 'big' in fmt else '<')+'9f',0,0,0,3,4,0,0,0,4)+bytes(13)))
        w.open(p)
        w.s.view(0,0)
        app.processEvents()
        w.toggle(True)
        for pt in w.s.xy(w.s.rel[:2]):
            QTest.mouseClick(w.s,Qt.LeftButton,pos=QPoint(*np.rint(pt).astype(int)))
        assert w.s.picks==[0,1],w.s.picks
        assert '5 原始单位' in w.result.text()
        w.s.view(0,90);app.processEvents()
        w.s.view(90,0);app.processEvents()
    p.write_bytes(head+b'x')
    try:read_ply(p)
    except ValueError:pass
    else:raise AssertionError
w.open('../scan05/near_2m.ply')
w.mode.setCurrentIndex(1)
app.processEvents()
assert w.grab().save('preview.png')
print('PASS')
