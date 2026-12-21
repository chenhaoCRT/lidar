import sys,os,math,traceback
from pathlib import Path
import numpy as np
from PyQt5.QtCore import Qt,QTimer,QPointF,QRectF,pyqtSignal
from PyQt5.QtWidgets import (QApplication,QMainWindow,QWidget,QLabel,QPushButton,QFileDialog,
 QComboBox,QSlider,QHBoxLayout,QVBoxLayout,QMessageBox,QShortcut,QCheckBox,QFrame)
from PyQt5.QtGui import QImage,QPainter,QPen,QColor,QFont,QKeySequence,QLinearGradient
from plyio import read_ply

PALETTE=['#ef6747','#ffd564','#44d6ac','#30a6ee','#6463dc']
def mapped(t):
    colors=np.array([QColor(s).getRgb()[:3] for s in PALETTE])
    return np.stack([np.interp(t,np.linspace(0,1,len(colors)),col) for col in colors.T],1).astype('u1')

def fmt(v):
    return f'{v:,.4f}'.rstrip('0').rstrip('.')

class Scene(QWidget):
    changed=pyqtSignal()
    def __init__(self):
        super().__init__()
        self.setMinimumSize(490,390)
        self.setMouseTracking(True)
        self.xyz=None
        self.mode=0
        self.sizepx=3
        self.unit='mm'
        self.grid=True
        self.measuring=False
        self.picks=[]
        self.last=None
        self.fast=False
        self.cache=None
        self.timer=QTimer(self,singleShot=True,interval=130)
        self.timer.timeout.connect(self.finish)
        self.yaw=self.pitch=0.
        self.zoom=1.
        self.pan=np.zeros(2)

    def load(self,xyz,rgb):
        self.xyz,self.rgb=xyz,rgb
        self.bounds=np.array([xyz.min(0),xyz.max(0)])
        self.center=self.bounds.mean(0)
        self.rel=(xyz-self.center).astype('f4')
        self.indices=np.arange(len(xyz),dtype='i4')
        self.picks=[]
        self.color()
        self.view(0,0)

    def color(self):
        if self.xyz is None:return
        mode=self.mode
        self.legend=None
        if mode==0 and self.rgb is not None: colors=self.rgb
        elif mode==3: colors=np.tile(np.uint8([145,216,234]),(len(self.xyz),1))
        else:
            y=self.xyz[:,1 if mode==2 else 2]
            a,b=np.percentile(y,[2,98])
            if a==b:a,b=y.min(),y.max()
            self.legend=(a,b)
            colors=mapped(np.clip((y-a)/max(b-a,1e-12),0,1))
        self.colors=np.empty((len(colors)+1,3),'u1')
        self.colors[:-1]=colors
        self.colors[-1]=[13,20,30]
        self.refresh()

    def refresh(self,quick=False):
        if quick:
            self.fast=True
            self.timer.start()
        self.cache=None
        self.update()

    def finish(self):
        self.fast=False
        self.refresh()

    def matrix(self):
        a,b=np.radians([self.yaw,self.pitch])
        c,s=np.cos(a),np.sin(a)
        d,t=np.cos(b),np.sin(b)
        return np.float32([[c,0,-s],[s*t,d,c*t],[s*d,-t,c*d]])

    def view(self,yaw,pitch):
        self.yaw,self.pitch=yaw,pitch
        self.fit()

    def fit(self):
        if self.xyz is None:return
        R=self.matrix()
        spans=np.abs(R[:2])@(self.bounds[1]-self.bounds[0])
        self.scale=.87*min(self.width()/max(spans[0],1e-10),self.height()/max(spans[1],1e-10))
        if not spans.any():self.scale=1.
        self.zoom=1.
        self.pan[:]=0
        self.finish()

    def xy(self,points):
        z=self.scale*self.zoom
        return (points@self.matrix()[:2].T)*[z,-z]+self.origin()

    def origin(self):
        return self.pan+np.array([self.width()/2,self.height()/2])

    def render(self):
        w,h=self.width(),self.height()
        idx=self.indices
        stride=max(1,math.ceil(len(idx)/90000)) if self.fast else 1
        p=self.rel[::stride]
        R=self.matrix()
        ox,oy=self.origin()
        s=self.scale*self.zoom
        def project(k):
            return p[:,0]*R[k,0]+p[:,1]*R[k,1]+p[:,2]*R[k,2]
        x=np.rint(ox+s*project(0));y=np.rint(oy-s*project(1))
        mask=(x>=0)&(x<w)&(y>=0)&(y<h)
        ids=idx[::stride][mask]
        # Nearest visible vertex wins. IDs remain original array offsets.
        order=np.argsort(project(2)[mask])
        flat=(y[mask].astype(np.int64)*w+x[mask].astype(np.int64))[order]
        buf=np.full(h*w,len(order),'i4')
        np.minimum.at(buf,flat,np.arange(len(order),dtype='i4'))
        buf=buf.reshape(h,w)
        diameter=min(self.sizepx,3) if self.fast else self.sizepx
        for axis in [1,0]:
            for step in range(diameter-1):
                v=buf if axis==0 else buf.T
                if step%2: np.minimum(v[:-1],v[1:],out=v[:-1])
                else: np.minimum(v[1:],v[:-1],out=v[1:])
        self.hit=np.append(ids[order],np.int32(-1))[buf]
        im=np.ascontiguousarray(self.colors[self.hit])
        self.cache=QImage(im.data,w,h,im.strides[0],QImage.Format_RGB888).copy()
        self.changed.emit()

    def resizeEvent(self,e):
        if self.xyz is not None and self.zoom==1 and not self.pan.any(): self.fit()
        self.refresh()

    def paintEvent(self,e):
        g=QPainter(self)
        g.fillRect(self.rect(),QColor('#0d141e'))
        if self.xyz is None:
            g.setPen(QColor('#9bb3cb'))
            g.setFont(QFont('Microsoft YaHei',15))
            g.drawText(self.rect(),Qt.AlignCenter,'拖入 PLY 文件，或按 Ctrl + O 打开')
            return
        if self.cache is None:self.render()
        g.drawImage(0,0,self.cache)
        g.setRenderHint(QPainter.Antialiasing)
        g.setFont(QFont('Microsoft YaHei',9))
        h,w=self.height(),self.width()
        val=100/(self.scale*self.zoom)
        base=10**math.floor(math.log10(val))
        length=min([1,2,5,10],key=lambda v:abs(v-val/base))*base
        pixels=int(length*self.scale*self.zoom)
        if self.grid:
            g.setPen(QPen(QColor(156,193,218,29),1))
            for x in range(w//2%pixels,w,pixels):g.drawLine(x,0,x,h)
            for y in range(h//2%pixels,h,pixels):g.drawLine(0,y,w,y)
        g.setPen(QColor('#e1edf5'))
        g.drawText(20,h-37,fmt(length)+' '+self.unit)
        g.drawLine(20,h-22,20+pixels,h-22)
        for x in (20,20+pixels):g.drawLine(x,h-26,x,h-18)
        for name,(x,y),color in zip('XYZ',self.matrix()[:2].T,['#ff7e78','#8be997','#78b9ff']):
            a=QPointF(58,59);v=QPointF(float(x)*37,-float(y)*37)
            g.setPen(QPen(QColor(color),2))
            g.drawLine(a,a+v)
            g.drawText(a+v*1.26+QPointF(-4,4),name)
        if self.legend:
            a,b=self.legend
            grad=QLinearGradient(w-205,0,w-20,0)
            for i,color in enumerate(PALETTE):grad.setColorAt(i/4,QColor(color))
            g.fillRect(w-205,h-27,185,6,grad)
            g.setPen(QColor('#e8f2fc'))
            g.drawText(w-205,h-36,fmt(a))
            g.drawText(QRectF(w-130,h-56,110,23),Qt.AlignRight|Qt.AlignVCenter,fmt(b))
        pts=self.xy(self.rel[self.picks])
        g.setPen(QPen(QColor('#fff178'),2))
        if len(pts)==2:g.drawLine(QPointF(*pts[0]),QPointF(*pts[1]))
        for label,pt in zip('AB',pts):
            a=QPointF(*pt)
            g.drawEllipse(a,5,5);g.drawText(a+QPointF(9,-6),label)

    def wheelEvent(self,e):
        if self.xyz is None:return
        old=self.zoom
        self.zoom=min(500,max(.02,old*1.18**(e.angleDelta().y()/120)))
        self.pan+=(np.array([e.x(),e.y()])-self.origin())*(1-self.zoom/old)
        self.refresh(True)

    def mousePressEvent(self,e):
        if self.xyz is None:return
        if self.measuring and e.button()==Qt.LeftButton:
            self.fast=False
            self.render()
            x,y=e.x(),e.y()
            y0,x0=max(0,y-8),max(0,x-8)
            box=self.hit[y0:y+9,x0:x+9]
            yy,xx=np.where(box>=0)
            if len(xx):
                k=np.argmin((xx+x0-x)**2+(yy+y0-y)**2)
                if len(self.picks)==2:self.picks.clear()
                self.picks.append(int(box[yy[k],xx[k]]))
                self.changed.emit();self.update()
            return
        self.last=e.pos()

    def mouseMoveEvent(self,e):
        if self.last is None or not e.buttons():return
        d=e.pos()-self.last
        self.last=e.pos()
        if e.buttons()&Qt.LeftButton and not e.modifiers()&Qt.ShiftModifier:
            self.yaw=(self.yaw+d.x()*.45)%360
            self.pitch=np.clip(self.pitch-d.y()*.45,-90,90)
        else:self.pan+=[d.x(),d.y()]
        self.refresh(True)

    def mouseReleaseEvent(self,e):
        self.last=None
        self.finish()

class Viewer(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('点云视图   /   PLY Viewer')
        self.resize(1220,790)
        self.setAcceptDrops(True)
        self.setStyleSheet("""
        QWidget{background:#111b28;color:#dfe9f6;font:10pt "Microsoft YaHei";}
        QPushButton,QComboBox{background:#203147;border:1px solid #31445c;padding:7px 11px;border-radius:5px}
        QPushButton:hover,QComboBox:hover{background:#304762}
        QPushButton:checked,QPushButton#open{background:#63dfc9;color:#092b2d;border-color:#63dfc9}
        QLabel#muted{color:#92a9c2;font-size:9pt}
        QLabel#title{font-size:13pt;font-weight:bold}
        QSlider::groove:horizontal{height:4px;background:#354961}
        QSlider::sub-page:horizontal{background:#65daca}
        QSlider::handle:horizontal{background:#65daca;width:14px;margin:-5px 0;border-radius:7px}
        """)
        root=QWidget(); self.setCentralWidget(root)
        main=QVBoxLayout(root);main.setContentsMargins(0,0,0,0);main.setSpacing(0)
        bar=QHBoxLayout();bar.setContentsMargins(18,12,18,12);main.addLayout(bar)
        title=QLabel('点云视图');title.setObjectName('title');bar.addWidget(title)
        bar.addSpacing(14)
        self.s=Scene()
        def button(text,slot,row=bar):
            b=QPushButton(text);b.clicked.connect(slot);row.addWidget(b);return b
        button('打开 PLY',self.choose).setObjectName('open')
        self.filename=QLabel('未打开文件');bar.addWidget(self.filename,1)
        for label,a,b in [('正视',0,0),('俯视',0,90),('侧视',90,0),('斜视',-32,22)]:
            button(label,lambda _,a=a,b=b:self.s.view(a,b))
        button('适应窗口',self.s.fit)
        button('保存 PNG',self.export)
        center=QHBoxLayout();center.setSpacing(0);main.addLayout(center,1)
        center.addWidget(self.s,1)
        pane=QWidget();pane.setFixedWidth(255);center.addWidget(pane)
        col=QVBoxLayout(pane);col.setContentsMargins(18,19,18,16);col.setSpacing(10)
        def label(t,muted=False):
            l=QLabel(t);col.addWidget(l)
            l.setTextFormat(Qt.PlainText)
            if muted:l.setObjectName('muted')
            return l
        label('点云信息',True)
        self.info=label('等待载入')
        self.info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        col.addSpacing(7)
        label('颜色',True)
        self.mode=QComboBox()
        self.mode.addItems(['原始 RGB','深度  ·  Z','高度  ·  Y','单色'])
        col.addWidget(self.mode)
        self.mode.currentIndexChanged.connect(self.setmode)
        self.sz=label('点大小    3 px',True)
        slider=QSlider(Qt.Horizontal);slider.setRange(1,9);slider.setValue(3)
        col.addWidget(slider)
        slider.valueChanged.connect(self.sizechange)
        grid=QCheckBox('等比例网格');grid.setChecked(True);col.addWidget(grid)
        grid.toggled.connect(self.gridchange)
        label('坐标单位标签（不换算）',True)
        self.units=QComboBox();self.units.addItems(['mm','cm','m','原始单位'])
        col.addWidget(self.units);self.units.currentTextChanged.connect(self.updateInfo)
        col.addSpacing(7)
        row=QHBoxLayout();col.addLayout(row)
        self.measure=button('两点测距',self.toggle,row);self.measure.setCheckable(True)
        button('清空',self.clear,row)
        self.result=label('开启后左键选择 A、B 两点',True)
        self.result.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.result.setMinimumHeight(80)
        col.addStretch()
        label('左键旋转    右键平移\n滚轮缩放    F 适应窗口\nEsc 退出测距    Ctrl+O 打开',True)
        self.s.changed.connect(self.updateInfo)
        for key,fn in [('Ctrl+O',self.choose),('F',self.s.fit),('Esc',lambda:self.toggle(False)),('Ctrl+S',self.export)]:
            QShortcut(QKeySequence(key),self,activated=fn)

    def clear(self):
        self.s.picks.clear();self.s.update();self.updateInfo()

    def toggle(self,v):
        self.measure.setChecked(v);self.s.measuring=v
        self.s.setCursor(Qt.CrossCursor if v else Qt.ArrowCursor)

    def gridchange(self,v):
        self.s.grid=v;self.s.update()

    def sizechange(self,v):
        self.sz.setText('点大小    %d px'%v)
        self.s.sizepx=v;self.s.refresh(True)

    def setmode(self,k):
        self.s.mode=k;self.s.color()

    def updateInfo(self,*_):
        s=self.s
        s.unit=self.units.currentText()
        if s.xyz is None:return
        s.update()
        self.info.setText(f'{len(s.xyz):,} 个有效点\n'+
            '\n'.join(f'{a} 跨度    {fmt(v)}' for a,v in zip('XYZ',s.bounds[1]-s.bounds[0]))+
            f'\n正交投影    {s.zoom:.2f} ×')
        pts=s.xyz[s.picks]
        text='\n'.join(t+'  '+'  '.join(f'{v:.1f}' for v in pt) for t,pt in zip('AB',pts))
        if len(pts)==2:text+=f'\n距离   {fmt(np.linalg.norm(pts[0]-pts[1]))} {s.unit}'
        self.result.setText(text or '开启后左键选择 A、B 两点')

    def choose(self):
        name,_=QFileDialog.getOpenFileName(self,'打开点云',str(self.path.parent) if hasattr(self,'path') else '','PLY 点云 (*.ply *.PLY)')
        if name:self.open(name)

    def open(self,name):
        try:
            xyz,rgb,n=read_ply(name)
        except Exception as e:
            QMessageBox.warning(self,'打开失败',str(e));return
        self.path=Path(name).resolve()
        self.filename.setTextFormat(Qt.PlainText)
        self.filename.setText(self.fontMetrics().elidedText(self.path.name,Qt.ElideMiddle,195))
        self.filename.setToolTip(str(self.path)+f'  /  跳过 {n-len(xyz)} 个无效点')
        self.setWindowTitle(self.path.name+'  —  点云视图')
        self.mode.model().item(0).setEnabled(rgb is not None)
        self.mode.setCurrentIndex(0 if rgb is not None else 1)
        self.units.setCurrentIndex(0 if self.path.name in ('near_2m.ply','scan_18mm.ply','scan344.ply','uncorrected.ply') else 3)
        self.toggle(False)
        self.s.load(xyz,rgb)
        self.updateInfo()

    def export(self):
        if self.s.xyz is None:return
        fn,_=QFileDialog.getSaveFileName(self,'保存当前视图',str(self.path.with_suffix('.view.png')),'PNG (*.png)')
        if fn:
            self.s.finish()
            if not self.s.grab().save(fn,'PNG'):QMessageBox.warning(self,'保存失败','无法写入图片')

    def dragEnterEvent(self,e):
        if any(u.toLocalFile().lower().endswith('.ply') for u in e.mimeData().urls()):e.acceptProposedAction()

    def dropEvent(self,e):
        for u in e.mimeData().urls():
            if u.toLocalFile().lower().endswith('.ply'):
                self.open(u.toLocalFile());e.acceptProposedAction();break

if __name__=='__main__':
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app=QApplication(sys.argv)
    app.setFont(QFont('Microsoft YaHei',10))
    w=Viewer()
    if sys.argv[1:2]==['--check-ui']:
        w.setAttribute(Qt.WA_DontShowOnScreen)
        w.show()
        w.open(sys.argv[2])
        w.mode.setCurrentIndex(1)
        app.processEvents()
        sys.exit(0 if w.grab().save(sys.argv[3]) else 1)
    w.show()
    base=Path(sys.executable if getattr(sys,'frozen',False) else __file__).resolve().parent
    sample=base.parent/'scan05_v2'/'near_2m.ply'
    if not sample.is_file(): sample=base.parent/'scan05'/'near_2m.ply'
    if len(sys.argv)>1:w.open(sys.argv[1])
    elif sample.is_file():
        w.open(sample)
        w.mode.setCurrentIndex(1)
    sys.exit(app.exec_())
