import numpy as np,cv2,os
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
os.chdir(Path(__file__).resolve().parent)
data=Path('scan_18mm.ply').read_bytes().split(b'end_header\n',1)[1]
a=np.frombuffer(data,dtype=[('p','<f4',3),('rgb','u1',3)])
X,Y,Z=a['p'].T
W,H=900,1100
def project(x,y,z):
 j=np.rint(x/2+450).astype(int);i=np.rint(880-y/2).astype(int)
 k=(i>=0)&(i<H)&(j>=0)&(j<W)&(z>=100)&(z<=3600)
 out=np.full((H,W),65535,np.uint16)
 np.minimum.at(out,(i[k],j[k]),z[k].round().astype(np.uint16))
 return out
def save(d,name):
 mm=np.where(d==65535,0,d).astype('uint16')
 assert cv2.imwrite(name+'.png',mm)
 assert np.array_equal(mm,cv2.imread(name+'.png',-1))
 print(name,np.count_nonzero(mm))
raw=project(X,Y,Z)
save(raw,'ortho_raw_mm')
# Recover adjacency from the scan mask, verified against the actual PLY.
mask=cv2.imread('depth_mm.png',-1)>0
P=np.full(mask.shape+(3,),np.nan)
assert mask.sum()==len(a)
P[mask]=a['p']
p,q=P[:-1],P[1:]
k=(np.linalg.norm(p-q,axis=2)<=24)&(abs(p[:,:,2]-q[:,:,2])<25)
D=raw.copy()
for t in np.arange(1,24)/24:
 D=np.minimum(D,project(*((1-t)*p[k]+t*q[k]).T))
D=cv2.erode(D,np.ones((1,3),np.uint8))
D[raw!=65535]=raw[raw!=65535]
save(D,'ortho_display_mm')
def color(d):
 out=cv2.applyColorMap(np.uint8(np.clip((2200.-d)*255/1700,0,255)),cv2.COLORMAP_TURBO)[:,:,::-1].copy()
 out[d==65535]=[16,24,36]
 return out
Image.fromarray(color(D)).save('ortho.png')
# Front and overhead with identical scale. Overhead encodes height by position only in 3D; same Z colors.
top=np.full((H,W),65535,np.uint16)
j=np.rint(X/2+450).astype(int);i=np.rint(1100-Z/2).astype(int)
k=(i>=0)&(i<H)&(j>=0)&(j<W)&(Y>=-440)&(Y<=1760)
np.minimum.at(top,(i[k],j[k]),Z[k].round().astype(np.uint16))
top=cv2.erode(top,np.ones((4,3),np.uint8))
bg='#101824'
im=Image.new('RGB',(1950,1440),bg)
draw=ImageDraw.Draw(im)
def label(x,y,t,sz=28,col='#e5edf5'):
 draw.text((x,y),t,font=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',sz),fill=col)
for x,arr,title,sub in [(50,D,'正视   |   横向 × 高度','局部插值显示，空白处没有可靠数据'),(1000,top,'俯视   |   横向 × 前向距离','机器人在下方，朝向上方。点迹已加粗')]:
 label(x,14,title,37)
 label(x,70,sub,25,'#bbc9da')
 im.paste(Image.fromarray(color(arr)),(x,125))
 draw.rectangle((x,125,x+900,1225),outline='#728199',width=2)
 for j in range(0,901,100):
  draw.line((x+j,1225,x+j,1213),fill='white',width=2)
label(50,1254,'两轴等比例   ·   每格 20 cm',29)
label(1000,1254,'颜色表示距转轴的前向距离 Z',29)
im.paste(Image.fromarray(color(np.linspace(500,2200,850)[None,:])).resize((850,22)),(1000,1314))
for i in range(6):label(977+i*170,1345,str(50+34*i)+' cm',23)
label(50,1313,'显示范围 180 × 220 cm   /   黑底为未覆盖区域',26,'#bbc9da')
im.resize((1365,1008),Image.Resampling.LANCZOS if hasattr(Image,'Resampling') else 1).save('comparison.png')

