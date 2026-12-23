"""Offline console acceptance: motion permitted exclusively on a labelled MOCK backend."""
import argparse
import json
from pathlib import Path
from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--url',default='http://127.0.0.1:8018')
    parser.add_argument('--out',type=Path,default=Path('robot_demo/artifacts/console_redesign_20261222'))
    parser.add_argument('--token-file',type=Path,default=Path('robot_demo/.api-token'))
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True);checks=[]
    with sync_playwright() as pw:
        browser=pw.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=browser.new_context(viewport={'width':1600,'height':1000},accept_downloads=True)
        assert context.request.get(args.url+'/healthz').json()['backend']=='mock','MOCK only'
        page=context.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        for name in ('console-log.js','app.js','spatial.js'):
            page.evaluate('(s)=>{new Function(s)}',Path('robot_demo/static',name).read_text())
        page.goto(args.url);page.fill('#token',args.token_file.read_text().strip());page.click('#connect-button')
        page.wait_for_function('state?.healthy && document.querySelectorAll(".joint-row").length===22')
        page.wait_for_function('document.querySelector("#sp-status").textContent.includes("同步")')
        page.wait_for_function('[...document.querySelectorAll(".camera[data-camera^=wrist] img")].every(i=>i.naturalWidth>0)')
        assert page.locator('.camera').count()==4
        assert page.locator('.control-sidebar > section').first.get_attribute('class').endswith('gripper-panel')
        assert page.locator('.control-sidebar > section').last.get_attribute('class').endswith('lift-panel')
        assert page.locator('.power-on, #gr-reference, #gr-sketch, #ep-ik-only').count()==0
        def grid_check():
            boxes=[page.locator(f'[data-camera="{key}"]').bounding_box() for key in ('head','head_depth','wrist_b','wrist_a')]
            assert abs(boxes[0]['y']-boxes[1]['y'])<2 and abs(boxes[2]['y']-boxes[3]['y'])<2
            assert boxes[2]['y']>boxes[0]['y'] and boxes[1]['x']>boxes[0]['x']
        grid_check();checks.append('22 compact sidebar axes, gripper first / lift last, explicit control modes, 2×2 cameras, debug UI removed')
        page.screenshot(path=str(args.out/'joint_mode.png'))
        page.click('#acquire');page.wait_for_function('lease?.automatic_power && state.control.leased')
        assert page.evaluate('lease.power_policy')=='retain'
        before_power=context.request.get(args.url+'/api/state').json()['parts']
        page.click('#prepare-arms');page.wait_for_function('state.powered_mask===3 && !pending && !state.control.busy')
        assert context.request.get(args.url+'/api/state').json()['parts']==before_power
        assert page.locator('#prepare-arms').inner_text()=='双臂已上电'
        assert all(page.locator(f'[data-part="{p}"] .part-badge').inner_text()=='已上电' for p in ('l','r'))
        lease_id=page.evaluate('lease.id')
        for part in ('l','r','h'):
            axis=7 if part!='h' else 1
            page.locator(f'[data-part="{part}"] [data-axis="{axis}"] .plus').click()
            page.wait_for_function('(p)=>state.control.owned_parts.includes(p) && !pending && !state.control.busy',arg=part)
            assert page.evaluate('lease.id')==lease_id
            assert page.evaluate('state.powered_mask')==(11 if part=='h' else 3)
        page.fill('#gripper-opening','30');page.click('#gripper-set')
        page.wait_for_function('!pending && state.grippers.l.opening===30')
        page.fill('#lift-cm','1');page.click('#lift-preview')
        page.wait_for_function('document.querySelector("#lift-status").textContent.includes("路径检查通过")')
        page.click('#lift-execute');page.wait_for_function('document.querySelector("#lift-status").textContent.includes("抬升完成")',timeout=30000)
        page.wait_for_function('!pending && !state.powered_mask')
        assert page.evaluate('lease.id')==lease_id
        checks.append('one acquisition, prepare both arms without motion, dual badges, L/R jog retain mask=3, head addition mask=11, gripper and exclusive lift cleanup')
        page.click('#endpoint-mode');page.wait_for_function('!document.querySelector("#ep-start").textContent.includes("等待")')
        grid_check()
        for axis,value in zip('xyz',[0,-120,0]):page.fill('#ep-'+axis,str(value))
        before=context.request.get(args.url+'/api/state').json()['parts']
        with page.expect_response('**/api/endpoint/preview',timeout=45000) as response:page.click('#ep-preview')
        assert response.value.ok,response.value.text()
        plan=response.value.json();assert plan['segment_count']>1
        assert context.request.get(args.url+'/api/state').json()['parts']==before
        assert page.locator('.segment-row').count()==plan['segment_count']
        assert 'X ' in page.inner_text('#ep-start') and 'X ' in page.inner_text('#ep-target')
        page.locator('#endpoint-panel').screenshot(path=str(args.out/'endpoint_plan.png'))
        page.check('#ep-confirm');page.click('#ep-execute')
        page.wait_for_function('document.querySelector("#ep-status").textContent.startsWith("全部 ")',timeout=45000)
        assert page.locator('.segment-row.verified').count()==plan['segment_count']
        checks.append('relative >100 mm seeded multi-segment IK, start/end cards, trajectory and per-segment joints, automatic arm power and feedback-verified execution')
        page.locator('[data-ep-mode="absolute"]').click();page.click('#ep-fill-current')
        assert page.locator('#ep-frame-wrap').is_hidden()
        page.fill('#ep-x','9000')
        with page.expect_response('**/api/endpoint/preview',timeout=45000) as response:page.click('#ep-preview')
        assert response.value.status==422
        assert page.locator('#ep-execute').is_disabled()
        page.wait_for_function('document.querySelector("#event-log").textContent.includes("IK 路径规划失败")')
        page.select_option('#log-level','ERROR');assert page.locator('#event-log li:not(.ERROR)').count()==0
        with page.expect_download() as event:page.click('#log-export')
        event.value.save_as(args.out/'runtime_log.json')
        assert any(x['component']=='ik' and x['level']=='ERROR' for x in json.loads((args.out/'runtime_log.json').read_text())['events'])
        page.select_option('#log-level','INFO');checks.append('absolute position mode, IK rejection prevents execution, server INFO/ERROR logs, level filter and JSON export')
        page.click('#acquire');page.wait_for_function('!lease && !state.control.leased && !state.powered_mask && !state.control.stopping')
        page.click('#joint-mode');page.locator('.control-sidebar').evaluate('(e)=>e.scrollTop=0')
        # Read a pixel while RGB-D continues refreshing, without any pause button.
        canvas=page.locator('#sp-rgb');canvas.click(position={'x':canvas.bounding_box()['width']/2,'y':canvas.bounding_box()['height']/2})
        page.wait_for_function('document.querySelector("#sp-point").textContent.startsWith("XYZ [")')
        checks.append('live RGB-D point pick without pausing video')
        page.evaluate('config.perception_available=false')
        page.wait_for_function('document.querySelector("#sp-status").textContent.includes("原始图像")')
        page.wait_for_function('[...document.querySelectorAll(".head-fallback")].every(i=>!i.classList.contains("hidden")&&i.naturalWidth>0)')
        assert page.locator('#ep-use-point').is_disabled()
        page.evaluate('config.perception_available=true')
        page.wait_for_function('document.querySelector("#sp-status").textContent.includes("同步")')
        assert page.locator('#sp-rgb').is_visible()
        checks.append('automatic raw RGB/depth fallback without extrinsics, picking disabled, aligned view recovers')
        page.screenshot(path=str(args.out/'joint_with_logs.png'))
        page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(300)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1'),'mobile horizontal overflow'
        page.screenshot(path=str(args.out/'mobile.png'),full_page=True)
        page.click('#endpoint-mode');page.wait_for_timeout(250)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1'),'endpoint mobile overflow'
        checks.append('390px layout, modes and logs usable without horizontal overflow')
        assert not errors,errors
        report={'backend':'mock','hardware_motion_performed':False,'checks':checks,'segments':plan['segment_count'],
                'javascript_errors':errors,'powered_mask':context.request.get(args.url+'/api/state').json()['powered_mask']}
        (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(report,ensure_ascii=False,indent=2));browser.close()


if __name__=='__main__':main()
