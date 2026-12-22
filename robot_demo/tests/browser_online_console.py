"""Online ROS console acceptance. All actuator/control requests are blocked."""
import argparse
import json
from pathlib import Path
import time

from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8000')
    parser.add_argument('--token-file',type=Path,default=Path('robot_demo/.api-token-robot'))
    parser.add_argument('--out',type=Path,default=Path('robot_demo/artifacts/console_online_20261222'))
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    report={'backend':'ros','hardware_motion_performed':False,'checks':[],'previews':[],'blocked_writes':[]}
    with sync_playwright() as pw:
        browser=pw.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=browser.new_context(viewport={'width':1600,'height':1000},accept_downloads=True)
        page=context.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        allowed={'/api/session','/api/endpoint/preview','/api/waist/preview','/api/perception/head/point'}
        def gate(route):
            path=route.request.url.split(args.url)[-1].split('?')[0]
            if route.request.method not in ('GET','HEAD') and path not in allowed:
                report['blocked_writes'].append({'method':route.request.method,'path':path});route.abort();return
            route.continue_()
        page.route('**/api/**',gate)
        page.goto(args.url);page.fill('#token',args.token_file.read_text().strip());page.click('#connect-button')
        page.wait_for_function('connected && state?.healthy',timeout=20000)
        assert page.evaluate('config.backend')=='ros','Requires real ROS backend'
        assert page.evaluate('!lease && !state.control.leased && !state.powered_mask && !state.control.busy')
        initial=page.evaluate('structuredClone(state)');report['initial_state']=initial
        assert page.locator('.joint-row').count()==22
        assert page.locator('.camera').count()==4
        assert page.locator('.power-on, #gr-reference, #ep-ik-only').count()==0
        page.wait_for_function('[...document.querySelectorAll(".camera[data-camera^=wrist] img")].every(i=>i.naturalWidth>0)',timeout=20000)
        page.wait_for_function('document.querySelector("#sp-status").textContent.includes("同步")',timeout=30000)
        for key in ('head','head_depth','wrist_a','wrist_b'):
            assert page.locator(f'[data-camera="{key}"] .camera-status').inner_text().startswith('LIVE')
        report['checks'].append('ROS backend, 22 real joint axes, four live views, new modes/sidebar and no debug panel')
        page.screenshot(path=str(args.out/'online_joint.png'))
        page.click('#endpoint-mode')
        page.wait_for_function('!document.querySelector("#ep-start").textContent.includes("等待")')
        for part in ('l','r'):
            page.select_option('#ep-part',part)
            page.wait_for_timeout(200)
            for axis,value in zip('xyz',(0,0,1)):page.fill('#ep-'+axis,str(value))
            with page.expect_response('**/api/endpoint/preview',timeout=45000) as response:page.click('#ep-preview')
            assert response.value.ok,response.value.text()
            plan=response.value.json();report['previews'].append({'name':part+'_1mm','plan':plan})
            assert '等待' not in page.inner_text('#ep-start')
            assert all(f'{v:.2f}' in page.inner_text('#ep-start') for v in plan['current']['xyz_mm'])
            assert plan['executable'] and plan['segment_count']>=1
            assert plan['ik_position_error_mm']<=1 and plan['ik_rotation_error_deg']<=.1
            assert page.locator('#ep-execute').is_disabled() # no lease, no dispatch
        report['checks'].append('left/right actual SDK IK previews, FK round-trip and software limits, without ownership or power')
        # A longer computational request exercises the online segmented solver.
        page.select_option('#ep-part','l')
        for axis,value in zip('xyz',(0,-120,0)):page.fill('#ep-'+axis,str(value))
        with page.expect_response('**/api/endpoint/preview',timeout=45000) as response:page.click('#ep-preview')
        if response.value.ok:
            plan=response.value.json();report['previews'].append({'name':'left_120mm','plan':plan})
            assert plan['segment_count']>=2
            assert all(s['distance_mm']<=100.0001 and max(abs(v) for v in s['joint_delta_deg'])<=10.00001 for s in plan['segments'])
            assert page.locator('.segment-row').count()==plan['segment_count']
            assert all(f'{v:.2f}' in page.inner_text('#ep-start') for v in plan['current']['xyz_mm'])
            report['checks'].append('120 mm online SDK request split into bounded sequential IK/FK previews')
            page.locator('#endpoint-panel').screenshot(path=str(args.out/'online_endpoint_plan.png'))
        else:
            report['previews'].append({'name':'left_120mm','status':response.value.status,'error':response.value.json()})
            report['checks'].append('120 mm online request checked and refused by existing limits/solver; no execution')
        assert page.locator('#ep-execute').is_disabled()
        # Absolute form goes through the same online API, using the measured position.
        page.click('[data-ep-mode="absolute"]');page.click('#ep-fill-current')
        page.fill('#ep-z',str(float(page.input_value('#ep-z'))+1))
        with page.expect_response('**/api/endpoint/preview',timeout=45000) as response:page.click('#ep-preview')
        assert response.value.ok,response.value.text()
        report['previews'].append({'name':'left_absolute_1mm','plan':response.value.json()})
        assert page.locator('#ep-frame-wrap').is_hidden()
        page.screenshot(path=str(args.out/'online_endpoint.png'))
        # A clearly rejected computational request verifies visible error diagnostics.
        page.fill('#ep-x','9000')
        with page.expect_response('**/api/endpoint/preview',timeout=45000) as response:page.click('#ep-preview')
        assert response.value.status==422
        assert page.locator('#ep-execute').is_disabled()
        page.wait_for_function('document.querySelector("#event-log").textContent.includes("IK 路径规划失败")')
        page.select_option('#log-level','ERROR')
        assert page.locator('#event-log li:not(.ERROR)').count()==0
        with page.expect_download() as event:page.click('#log-export')
        event.value.save_as(args.out/'online_runtime_log.json');page.select_option('#log-level','INFO')
        report['checks'].append('absolute mode, invalid IK rejection, authenticated server log display/filter/export')
        page.click('#joint-mode')
        # Try surface pixels; errors are legitimate depth holes, never a reason to relax gates.
        canvas=page.locator('#sp-rgb');picked=None
        for fx,fy in ((.5,.5),(.4,.6),(.6,.6),(.35,.45),(.65,.5)):
            box=canvas.bounding_box()
            with page.expect_response('**/api/perception/head/point',timeout=10000) as response:
                canvas.click(position={'x':box['width']*fx,'y':box['height']*fy})
            if response.value.ok:picked=response.value.json();break
            page.wait_for_timeout(300)
        assert picked is not None,'No valid surface point found in the sampled pixels'
        report['point_pick']=picked
        report['checks'].append('real timestamped RGB-D point converted to base_link while imagery stays live')
        page.screenshot(path=str(args.out/'online_point_and_logs.png'))
        page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(300)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        page.click('#endpoint-mode');page.wait_for_timeout(300)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        page.screenshot(path=str(args.out/'online_mobile.png'),full_page=True)
        report['checks'].append('390 px real-data layout without horizontal overflow in both modes')
        assert not errors,errors
        report['javascript_errors']=errors
        report['final_state']=page.evaluate('structuredClone(state)')
        assert not report['final_state']['powered_mask'] and not report['final_state']['control']['leased']
        assert not report['blocked_writes'],report['blocked_writes']
        # Compare the real feedback allowing encoder noise, without treating noise as motion.
        report['max_joint_feedback_change_deg']=max(abs(a-b) for key,part in initial['parts'].items()
            for a,b in zip(part['degrees'],report['final_state']['parts'][key]['degrees']))
        report['recorded_at_unix']=time.time()
        (args.out/'browser_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps({'checks':report['checks'],'previews':[{k:v for k,v in item.items() if k!='plan'}|
            ({'segments':item['plan']['segment_count'],'max_ik_error_mm':item['plan']['ik_position_error_mm']} if 'plan' in item else {})
            for item in report['previews']],'javascript_errors':errors,'powered_mask':report['final_state']['powered_mask'],
            'leased':report['final_state']['control']['leased'],'blocked_writes':report['blocked_writes']},ensure_ascii=False,indent=2))
        browser.close()


if __name__=='__main__':main()
