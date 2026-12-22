import urllib.request as u,urllib.error as e,json,time
base='http://127.0.0.1:18763/scan'
cfg=dict(upper=30,lower=-81,step=.1,exposure=50,gain=60,delay=25,threshold=14,focal=18,baseline=110,offset=-4,near=2000)
def post(a,body,origin='https://robot.utell.asia'):
    return u.urlopen(u.Request(base+'/'+a,json.dumps(body).encode(),headers={'Origin':origin,'X-Scan':'1'}),timeout=6).read()
assert b'ASI1600MC' in u.urlopen(base).read()
for a,origin,code in [('preview','https://example.org',403),('preview','https://robot.utell.asia',400)]:
    try:post(a,{},origin)
    except e.HTTPError as err:assert err.code==code
    else:raise AssertionError
def state():return json.load(u.urlopen(base+'/state'))
assert state()['phase']=='空闲' and not state()['live']
post('preview',cfg)
try:
    time.sleep(4)
    images=[]
    for _ in range(2):
        s=state()
        assert s['live'] and s['age']<3
        data=u.urlopen(base+'/live.jpg').read()
        assert data.startswith(b'\xff\xd8')
        images.append(data)
        time.sleep(1.4)
    assert images[0]!=images[1]
    print('jpeg bytes',[len(x) for x in images])
finally:post('stop',{})
time.sleep(2)
assert not state()['live']
print('all passed')
