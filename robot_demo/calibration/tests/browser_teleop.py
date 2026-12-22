"""Run against an already running local MOCK service. Never drives hardware."""
import argparse
import json
from pathlib import Path
from zipfile import ZipFile

from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--url',default='http://127.0.0.1:8014')
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    token=(Path(__file__).resolve().parents[2]/'.api-token').read_text().strip()
    report={'backend':'mock','hardware_connected':False,'checks':[]}
    with sync_playwright() as p:
        browser=p.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=browser.new_context(viewport={'width':1440,'height':1000},accept_downloads=True)
        response=context.request.get(args.url+'/healthz')
        assert response.ok and response.json()['backend']=='mock','MOCK only'
        page=context.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto(args.url)
        page.locator('#token').fill(token);page.locator('#login-form button').click()
        page.wait_for_function('connected')
        # Compile with the browser JS engine, including deferred module hooks.
        for name in ('app.js','teleop.js','automation.js'):
            source=context.request.get(args.url+'/static/'+name).text()
            page.evaluate('(source)=>{new Function(source)}',source)

        def api(path,data=None):
            r=context.request.post(args.url+path,data=data) if data is not None else context.request.get(args.url+path)
            assert r.ok,(path,r.status,r.text()[:500])
            return r.json()

        page.locator('#camera').select_option('wrist_a');page.locator('#mode').select_option('handeye')
        assert page.input_value('#mount')=='right'
        page.locator('#name').fill('遥操作采集 · 浏览器离线验收')
        page.locator('#fixed').check();page.locator('#serial-confirmed').check();page.locator('#create').click()
        page.wait_for_function('active?.id && !locked')
        ident=page.evaluate('active.id')
        page.wait_for_function("!document.querySelector('#capture').disabled")
        assert '40 / 40'==page.locator('#corner-count').inner_text()
        assert page.locator('[data-action="handeye"]').is_disabled()
        assert '右腕' in page.locator('#guide-camera').inner_text()
        # Space works only from page background; capture preserves raw frame and pose.
        page.locator('#capture').evaluate('(b)=>b.blur()');page.locator('body').press('Space')
        page.wait_for_function('active?.samples.length===1 && !locked')
        page.wait_for_function("document.querySelector('#guide-live').textContent.includes('重复')")
        assert page.locator('#capture').is_disabled()
        report['checks'].append('right A mount default, 40 corners, insufficient-data solve gate, Space capture, duplicate-pose gate')
        page.screenshot(path=str(args.out/'teleop_first_sample.png'),full_page=True)
        for i in range(1,30):
            api('/api/mock/advance',{})
            api(f'/api/sessions/{ident}/capture',{'role':'train' if i<24 else 'validation'})
        page.reload();page.wait_for_function('connected')
        page.locator('#session-list').select_option(ident)
        page.wait_for_function('(id)=>active?.id===id && !locked',arg=ident)
        assert page.locator('#train-count').inner_text()=='24'
        assert page.locator('#validation-count').inner_text()=='6'
        assert '预检通过' in page.locator('#guide-state').inner_text()
        assert page.locator('#guide-metrics > div').count()==6
        page.locator('[data-action="handeye"]').click()
        page.wait_for_function('active?.result && !solving',timeout=60000)
        result=api('/api/sessions/'+ident)['result']
        assert result['backend']=='mock'
        passed=all(result[role]['max_position_mm']<=5 and result[role]['max_rotation_deg']<=1 for role in ('training','validation'))
        passed=passed and not result['quality_evaluation']['review_required']
        assert result['status']==('candidate_pass' if passed else 'needs_review')
        assert page.locator('#handeye-quality').is_visible()
        assert page.locator('#handeye-quality-metrics > div').count()==4
        report['quality']={k:result[k] for k in ('status','training','validation')}
        report['checks'].append('24 training + 6 validation poses, coverage/tilt plots, held-out fit and extended diagnostics shown')
        page.screenshot(path=str(args.out/'teleop_results_desktop.png'),full_page=True)
        with page.expect_download() as event:page.locator('#guide-export').click()
        path=args.out/'handeye_quality.json';event.value.save_as(path)
        exported=json.loads(path.read_text())
        assert exported['data_quality']['counts']['train']==24 and exported['extrinsic_quality']
        assert not exported['hardware_motion_requested']
        with page.expect_download() as event:page.locator('#export').click()
        path=args.out/'teleop_mock.zip';event.value.save_as(path)
        with ZipFile(path) as z:
            assert {'data_quality.json','handeye_quality.json','candidate_handeye.yaml'}<=set(z.namelist())
            assert len([n for n in z.namelist() if n.startswith('images/')])==30
        page.locator('#samples-body select').first.select_option('excluded')
        page.wait_for_function('active?.result.stale && !locked')
        assert '过期' in page.locator('#result-status').inner_text()
        assert '过期' in page.locator('#handeye-quality-notes').inner_text()
        report['checks'].append('quality JSON and raw-image ZIP exports, sample exclusion invalidates result')
        # A live-preview error disables capture and keeps the actual error visible.
        page.route('**/api/live/**',lambda route:route.fulfill(status=422,json={'detail':'离线测试：实际关节尚未停稳'}))
        page.wait_for_function("document.querySelector('#guide-live').textContent.includes('离线测试')")
        page.wait_for_timeout(600)
        assert page.locator('#capture').is_disabled()
        assert '离线测试' in page.locator('#guide-live').inner_text()
        page.unroute('**/api/live/**')
        page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(600)
        page.screenshot(path=str(args.out/'teleop_results_mobile.png'),full_page=True)
        overflow=page.evaluate('''()=>({width:innerWidth,scroll:document.documentElement.scrollWidth,
          offenders:[...document.querySelectorAll('body *')].filter(e=>!e.closest('.table-wrap'))
          .map(e=>({tag:e.tagName,id:e.id,right:e.getBoundingClientRect().right,width:e.getBoundingClientRect().width}))
          .filter(e=>e.right>innerWidth+1&&e.width>0)})''')
        assert overflow['scroll']<=overflow['width']+1,overflow
        assert not api('/api/automation')['running']
        report['checks'].append('failed preview blocks capture with reason, 390px layout, no automation/control service requested')
        assert not errors,errors
        report['javascript_errors']=errors;report['session_id']=ident
        browser.close()
    (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'checks':report['checks'],'javascript_errors':report['javascript_errors']},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
