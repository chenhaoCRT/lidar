"""Run with python tests/viewer_browser.py <full.ply> <near.ply>. No network or device."""
import sys
from pathlib import Path
from playwright.sync_api import sync_playwright
root=Path(__file__).resolve().parents[1]
def serve(route):
    path=route.request.url.split('?')[0].split('/')[-1]
    if path=='scan':return route.fulfill(path=root/'console/index.html',content_type='text/html; charset=utf-8')
    if path=='state':return route.fulfill(json=dict(phase='空闲',runs=['sample'],done=['sample'],live=False,age=None,free=10,count=0,progress=dict(percent=45.5,label='已结束',count=100),sensor=dict(age=.5,angle=42,position=120,mode=0,rpy=[1,-59,2],gyro=[0,1,2])))
    if path=='depth.bin':return route.fulfill(body=(675).to_bytes(2,'little')*1164*918)
    if path=='depth.png':return route.fulfill(path=Path(sys.argv[1]).with_name('depth.png'),content_type='image/png')
    if path in ('near.ply','cloud.ply'):return route.fulfill(path=sys.argv[1+(path=='near.ply')])
    route.fulfill(status=404)
with sync_playwright() as p:
    browser=p.chromium.launch(channel='chrome',headless=True)
    page=browser.new_page()
    errors=[]
    page.on('pageerror',lambda err:errors.append(str(err)))
    page.route('**/*',serve)
    page.goto('http://localhost/scan')
    page.wait_for_function("()=>shaft.textContent==='42.00°' && !up.disabled && depthData!==null")
    page.click('#result')
    assert page.inner_text('#pct')=='45.5%'
    assert '675 mm' in page.inner_text('#reading')
    page.on('dialog',lambda dialog:(errors.append(dialog.message),dialog.dismiss()))
    for name,idx in [('showNear',2),('showAll',1)]:
        page.click('#'+name)
        count=Path(sys.argv[idx]).read_bytes()[:256].split(b'element vertex ')[1].splitlines()[0].decode()
        page.wait_for_function('n=>cloudInfo.textContent.includes(Number(n).toLocaleString())',arg=count,timeout=8000)
        page.wait_for_function('()=>cloudCanvas.width>1')
        page.wait_for_function('()=>cloudCanvas.getContext("2d").getImageData(0,0,cloudCanvas.width,cloudCanvas.height).data.some(x=>x>0)')
        print(name,count)
        page.click('#sideView')
        page.click('#topView')
        page.click('#homeView')
        page.select_option('#cloudMode','rgb')
        page.select_option('#cloudMode','depth')
    page.set_viewport_size({'width':390,'height':844})
    page.locator('#cloudCanvas').screenshot(path=str(root.parent/'ply-check.png'))
    page.click('#hideCloud')
    assert page.is_hidden('#cloudPanel') and not errors,errors
    browser.close()
