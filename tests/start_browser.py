"""Intercept all requests, never connect to hardware."""
from pathlib import Path
from playwright.sync_api import sync_playwright
html=Path(__file__).resolve().parents[1]/'console/index.html'
keys=['upper','lower','step','threshold','exposure','gain','delay','focal','baseline','offset','near']
def settings(body):return sorted(body)==sorted(keys) and not {'safe','align','startKey'}&set(body)
with sync_playwright() as p:
    browser=p.chromium.launch(channel='chrome')
    for w in (390,1280):
        page=browser.new_page(viewport=dict(width=w,height=820))
        calls=[]
        dialogs=[]
        images=[]
        state=dict(phase='空闲',blocked='电机串口离线',runs=[],done=[],count=0,live=False,laser=False,manualLight=False,onAge=None,offAge=None)
        def serve(route):
            url=route.request.url
            if url.endswith('/scan'):return route.fulfill(path=html,content_type='text/html; charset=utf-8')
            if url.endswith('/state'):return route.fulfill(json=state)
            if '/live.jpg?' in url or '/live_on.jpg?' in url or '/live_off.jpg?' in url:
                return route.fulfill(path=html.parents[1]/'26-12-20-可行性验证/scan05_v2/preview.png',content_type='image/png')
            if route.request.method=='POST':
                action=url.rsplit('/',1)[1]
                if action=='preview':state.update(live=True,age=.3)
                if action in ('start','jog','top','bottom','laser'):
                    calls.append((action,route.request.post_data_json))
                    if action=='start' and sum(a=='start' for a,_ in calls)==1:return route.fulfill(status=400,json=dict(error='测试拒绝'))
                    if action=='start':state.update(phase='扫描中')
                    return route.fulfill(json=dict(token='mock'))
            route.fulfill(json={})
        def motion(action):return [body for a,body in calls if a==action]
        page.on('dialog',lambda dialog:(dialogs.append(dialog.message),dialog.dismiss()))
        page.route('**/*',serve)
        page.goto('http://localhost/scan')
        page.set_default_timeout(8000)
        page.wait_for_function("()=>document.querySelector('#feedback').textContent==='电机串口离线'")
        assert page.is_disabled('#start') and page.is_disabled('#toUpper') and page.is_disabled('#toLower') and page.is_disabled('#lightOn')
        # One click is one request: no confirmation box, no safety checkbox, no dialog.
        assert page.locator('#confirmBox,#safe,#accept,#cancel').count()==0
        # Up is where the angle gets smaller on this rig, so the upper limit holds the smaller angle.
        assert page.locator('#range label:nth-of-type(1)').inner_text().startswith('上限') and page.locator('#range input:nth-of-type(1)').input_value()=='-81'
        assert page.locator('#range label:nth-of-type(2)').inner_text().startswith('下限') and page.locator('#range input:nth-of-type(2)').input_value()=='30'
        assert page.locator('#range input').nth(2).get_attribute('min')=='0.05' and page.locator('#range input').nth(2).get_attribute('max')=='1'
        assert page.locator('#picture option').all_inner_texts()==['关激光','开激光','两图之差']
        state.update(blocked='')
        # The laser needs no camera: with the preview off, the page starts it first and then the laser.
        with page.expect_request(lambda r:r.url.endswith('/scan/preview')):
            page.click('#lightOn')
        with page.expect_request(lambda r:r.url.endswith('/scan/laser')) as laser:pass    # sent once a frame is fresh
        assert settings(laser.value.post_data_json)
        # The buttons are named as the settings are: 直达上限 goes to the 上限, 直达下限 to the 下限.
        # The values travel under the server's numeric names: 上限 is "lower", 下限 is "upper".
        upper_limit=page.locator('#range label').filter(has_text='上限').locator('input').input_value()
        lower_limit=page.locator('#range label').filter(has_text='下限').locator('input').input_value()
        with page.expect_request(lambda r:r.url.endswith('/scan/top')) as top:page.click('#toUpper')
        with page.expect_request(lambda r:r.url.endswith('/scan/bottom')) as bottom:page.click('#toLower')
        for request in (laser.value,top.value,bottom.value):
            assert settings(request.post_data_json)
            assert request.post_data_json['lower']==float(upper_limit) and request.post_data_json['upper']==float(lower_limit)
        # The angular resolution is typed, not picked from a list.
        page.fill('#range label:nth-of-type(3) input','0.25')
        with page.expect_request(lambda r:r.url.endswith('/scan/start')):page.click('#start')
        page.wait_for_function("()=>document.querySelector('#feedback').textContent.includes('测试拒绝')")
        assert '未能启动' in page.inner_text('#feedback')
        with page.expect_request(lambda r:r.url.endswith('/scan/start')) as start:page.click('#start')
        assert settings(start.value.post_data_json) and start.value.post_data_json['step']==.25
        page.wait_for_function("()=>document.querySelector('#start').textContent==='扫描中'")
        assert [a for a,_ in calls]==['laser','top','bottom','start','start'] and page.is_disabled('#start')
        state.update(live=True,age=.2,count=1,stage=dict(label='逐点采集',goal=-81,remaining=20,corrections=1,valid=1000),elapsed=85)
        page.wait_for_function("()=>document.querySelector('#cam').naturalWidth>0 && !document.querySelector('#cam').hidden")
        assert '已回退 1 次' in page.inner_text('#motionDetail')
        state.update(phase='空闲',sensor=dict(age=.5,angle=42,position=120,mode=0,rpy=[1,-59,2],gyro=[0,1,2]))
        page.wait_for_function("()=>!document.querySelector('#up').disabled")
        # Any angle from 0.1 to 10 degrees, in 0.01 steps, goes out as one jog request.
        # Up is the direction in which the angle gets smaller.
        for value,button,delta in [('7.25','#up',-7.25),('0.13','#down',0.13),('10','#down',10),('0.1','#up',-0.1)]:
            page.fill('#increment',value)
            with page.expect_request(lambda r:r.url.endswith('/scan/jog')) as jog:page.click(button)
            body=jog.value.post_data_json
            assert body['delta']==delta and settings(body) and sorted(body)==sorted(keys+['delta'])
        for value in ('0.05','10.5',''):
            page.fill('#increment',value)
            sent=len(motion('jog'))
            page.click('#up')
            page.wait_for_timeout(600)
            assert len(motion('jog'))==sent
        # Settings outside their range are refused by the input itself, nothing is sent.
        for value in ('0.04','1.5'):
            page.fill('#range label:nth-of-type(3) input',value)
            sent=len(motion('start'))
            page.click('#start')
            page.wait_for_timeout(600)
            assert len(motion('start'))==sent
        assert not dialogs,dialogs
        print(w,'OK')
        page.close()
    browser.close()
