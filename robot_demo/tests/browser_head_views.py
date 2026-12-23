"""Head display modes, native-space picking and video cadence; no actuator writes."""
import argparse
import asyncio
import json
from pathlib import Path
import statistics
import time

from playwright.async_api import async_playwright


async def run(args):
    args.out.mkdir(parents=True,exist_ok=True)
    report={'hardware_commands_sent':False,'backend':args.backend,'checks':[],'samples':[],'frame_errors':[]}
    async with async_playwright() as pw:
        browser=await pw.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=await browser.new_context(viewport={'width':1600,'height':1000})
        assert (await (await context.request.get(args.url+'/healthz')).json())['backend']==args.backend
        page=await context.new_page();errors=[];blocked=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        async def gate(route):
            path=route.request.url.split('/api/',1)[-1].split('?',1)[0]
            if route.request.method not in ('GET','HEAD') and path not in ('session','perception/head/point'):
                blocked.append(path);await route.abort();return
            await route.continue_()
        await page.route('**/api/**',gate)
        async def slow_endpoint(route):
            await asyncio.sleep(2)
            await route.fulfill(status=503,json={'detail':'synthetic slow endpoint status'})
        if args.backend=='mock':await page.route('**/api/endpoint/state?*',slow_endpoint)
        async def sample(response):
            if '/api/perception/head/frame?' not in response.url:return
            if response.status!=200:
                report['frame_errors'].append({'status':response.status,'body':await response.json()})
                return
            d=await response.json()
            report['samples'].append({'at':time.monotonic(),'frame_id':d['frame_id'],'image_stamp':d['image_stamp'],'view':d.get('depth_view'),
                                      'processing_ms':d.get('processing_ms'),'image_age_ms':d.get('image_age_ms'),
                                      'source_received_age_ms':d.get('source_received_age_ms'),
                                      'request_ms':response.request.timing.get('responseEnd'),
                                      'rgb_depth_skew_ms':d.get('rgb_depth_skew_ms'),'picking_ready':d.get('picking_ready'),
                                      'raw_depth_valid_fraction':d.get('raw_depth_valid_fraction')})
        page.on('response',sample)
        await page.goto(args.url);await page.fill('#token',args.token_file.read_text().strip());await page.click('#connect-button')
        await page.wait_for_function('connected && state?.healthy')
        await page.wait_for_function('document.querySelector("#depth-kind").textContent.includes("原生深度 ·")')
        await page.wait_for_timeout(args.sample_seconds*1000)
        rows=[r for r in report['samples'] if r['view']=='native']
        unique={r['image_stamp']:r for r in rows};ordered=list(unique.values())
        assert len(ordered)>=8,report['samples']
        fps=(len(ordered)-1)/(ordered[-1]['at']-ordered[0]['at'])
        report['fresh_native_fps']=fps;report['median_processing_ms']=statistics.median(r['processing_ms'] for r in ordered)
        (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        assert fps>=6,fps
        report['checks'].append('native default and >=6 fresh frames/s'+('; synthetic slow endpoint read does not block RGB-D' if args.backend=='mock' else ' on the real robot'))
        async def pick(canvas,space):
            box=await page.locator(canvas).bounding_box()
            async with page.expect_response('**/api/perception/head/point') as event:
                await page.locator(canvas).click(position={'x':box['width']/2,'y':box['height']/2})
            response=await event.value;body=await response.json()
            if args.backend=='mock':assert response.ok,body
            if response.ok:assert body['pixel_space']==space and all(isinstance(x,(int,float)) for x in body['base_xyz_mm'])
            return {'status':response.status,'pixel_space':body.get('pixel_space'),'quality':body.get('quality')}
        report['native_pick']=await pick('#sp-depth','depth')
        report['native_rgb_pick']=await pick('#sp-rgb','color')
        await page.screenshot(path=str(args.out/'native.png'))
        for mode,expected in [('aligned','显示补孔'),('aligned_raw','原始空洞')]:
            await page.select_option('#depth-view',mode)
            await page.wait_for_function('(label)=>document.querySelector("#depth-kind").textContent.includes(label)',arg=expected)
            assert await page.locator('#sp-depth').get_attribute('width')==await page.locator('#sp-rgb').get_attribute('width')
            report[mode+'_pick']=await pick('#sp-depth','color')
            await page.screenshot(path=str(args.out/(mode+'.png')))
        await page.select_option('#depth-range','1.5')
        await page.wait_for_function('document.querySelector("#depth-far").textContent==="1.5 m"')
        report['checks'].append('native depth optical-space pick, aligned measurement pick, display-only fill, raw holes and dynamic depth scale')
        await page.set_viewport_size({'width':390,'height':844});await page.wait_for_timeout(250)
        assert await page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        await page.screenshot(path=str(args.out/'mobile.png'),full_page=True)
        assert not errors,errors
        assert not blocked,blocked
        report['javascript_errors']=errors;report['blocked_writes']=blocked
        report['checks'].append('390px layout, no JavaScript errors and no actuator requests')
        await browser.close()
    (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='samples'},ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--url',default='http://127.0.0.1:8024')
    p.add_argument('--backend',choices=['mock','ros'],default='mock')
    p.add_argument('--token-file',type=Path,default=Path('robot_demo/.api-token'))
    p.add_argument('--sample-seconds',type=float,default=3.,help='Native video observation window; use 30 for online stability checks')
    p.add_argument('--out',type=Path,default=Path('robot_demo/artifacts/head_view_20261222/browser_head'))
    asyncio.run(run(p.parse_args()))
