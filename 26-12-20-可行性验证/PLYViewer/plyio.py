"""Read scalar vertex properties without interpreting faces or normalizing coordinates."""
import numpy as np

TYPES=dict(char='i1',uchar='u1',short='i2',ushort='u2',int='i4',uint='u4',
           float='f4',double='f8',int8='i1',uint8='u1',int16='i2',uint16='u2',
           int32='i4',uint32='u4',float32='f4',float64='f8')

def read_ply(path):
    with open(path,'rb') as f:
        if f.readline(32).strip()!=b'ply':
            raise ValueError('文件缺少 PLY 标识')
        fmt=None
        fields=[]
        count=None
        vertex=False
        for _ in range(4096):
            b=f.readline(8192)
            if not b: raise ValueError('文件头不完整')
            t=b.decode('ascii','replace').split()
            if not t: continue
            if t[0]=='end_header': break
            if t[0]=='format': fmt=t[1]
            if t[0]=='element':
                vertex=t[1]=='vertex'
                if vertex: count=int(t[2])
                elif count is None and int(t[2])>0: raise ValueError('仅支持顶点在前的 PLY')
            if t[0]=='property' and vertex:
                if t[1] not in TYPES: raise ValueError('不支持此顶点属性类型 '+t[1])
                fields.append((t[2].lower(),TYPES[t[1]]))
        else: raise ValueError('文件头过长')
        if not count or not 0<count<=10000000: raise ValueError('顶点数应为 1 至 1000 万')
        dt=np.dtype(fields)
        if not {'x','y','z'}<=set(dt.names): raise ValueError('顶点缺少 X、Y、Z')
        if dt.itemsize*count>1500000000: raise ValueError('顶点数据过大')
        if fmt=='ascii':
            def lines():
                for i in range(count):
                    row=f.readline(65536)
                    if not row: raise ValueError('顶点数据不完整')
                    yield row
            a=np.loadtxt(lines(),dtype=dt,ndmin=1)
        elif fmt in ('binary_little_endian','binary_big_endian'):
            a=np.fromfile(f,dt.newbyteorder('<' if 'little' in fmt else '>'),count)
        else: raise ValueError('不支持的 PLY 格式')
        if len(a)!=count: raise ValueError('顶点数据不完整')
    xyz=np.column_stack([a[k] for k in 'xyz']).astype(np.float64)
    ok=np.isfinite(xyz).all(axis=1)
    if not ok.any(): raise ValueError('没有有效坐标')
    rgb=None
    for names in [('red','green','blue'),('r','g','b'),('diffuse_red','diffuse_green','diffuse_blue')]:
        if set(names)<=set(dt.names):
            c=np.column_stack([a[k][ok] for k in names])
            if c.dtype.kind=='f' and np.nanmax(c)<=1: c=c*255
            elif c.dtype.kind=='u' and c.dtype.itemsize==2: c=c/257
            rgb=np.nan_to_num(c).clip(0,255).astype('u1')
            break
    return xyz[ok],rgb,count
