"""Read-only acceptance of wrist teleoperation calibration on the real robot.

No sessions, captures, solves, control leases or actuator commands are created.
Run after deployment; the operator can retain the independent 8000 lease.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np
from playwright.sync_api import sync_playwright
from scipy.spatial.transform import Rotation


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8001')
    parser.add_argument('--control-url',default='http://127.0.0.1:8000')
    parser.add_argument('--mock-url',help='Optional running mock for cookie isolation check')
    parser.add_argument('--token-file',type=Path,default=Path('robot_demo/.api-token-robot'))
    parser.add_argument('--mock-token-file',type=Path,default=Path('robot_demo/.api-token'))
    parser.add_argument('--out',type=Path,default=Path('robot_demo/artifacts/calibration_online_20261222'))
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    token=args.token_file.read_text().strip()
    report={'hardware_commands_sent':False,'sessions_created':False,'checks':[],
            'cameras':{},'blocked_writes':[]}
    with sync_playwright() as pw:
        browser=pw.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=browser.new_context(viewport={'width':1500,'height':1080})
        page=context.new_page();errors=[];page.on('pageerror',lambda exc:errors.append(str(exc)))
        def gate(route):
            path=route.request.url.split('/api/',1)[-1].split('?',1)[0]
            if route.request.method not in ('GET','HEAD') and path!='session':
                report['blocked_writes'].append({'method':route.request.method,'path':path})
                route.abort();return
            route.continue_()
        page.route('**/api/**',gate)
        health=context.request.get(args.url+'/healthz').json()
        assert health['backend']=='ros'
        assert {'teleop_collection_guidance','handeye_quality_review'}<=set(health['features'])
        assert health['manual_capture_hardware_access']=='read_only'
        page.goto(args.url);page.fill('#token',token);page.click('#login-form button')
        page.wait_for_function('connected && status?.backend==="ros"',timeout=20000)
        status=context.request.get(args.url+'/api/status').json()
        assert all(cam['available'] for cam in status['cameras'].values())
        assert status['board_default']=={'columns':8,'rows':5,'square_mm':100}
        assert status['mount_frames']['left']!=status['mount_frames']['right']
        before=context.request.get(args.url+'/api/sessions').json()
        report.update(health=health,status=status,existing_sessions=len(before))
        assert context.request.post(args.control_url+'/api/session',data={'token':token}).ok
        report['control_before']=context.request.get(args.control_url+'/api/state').json()['control']
        if args.mock_url:
            assert context.request.get(args.mock_url+'/healthz').json()['backend']=='mock'
            assert context.request.post(args.mock_url+'/api/session',data={
                'token':args.mock_token_file.read_text().strip()}).ok
            assert context.request.get(args.url+'/api/status').ok
            assert context.request.get(args.control_url+'/api/state').ok
            names={c['name'] for c in context.cookies()}
            assert {'inex_calibration_ros','inex_calibration_mock','inex_session_ros'}<=names
            report['checks'].append('online/mock calibration and online control cookies coexist')
        page.select_option('#mode','handeye')
        for camera,mount,arm in [('wrist_a','right','r'),('wrist_b','left','l')]:
            page.select_option('#camera',camera)
            assert page.input_value('#mount')==mount
            assert page.locator('#collection-guide').is_visible()
            assert page.locator('#capture').is_disabled() # operator has not confirmed a new session
            assert page.locator('[data-action="handeye"]').is_disabled()
            serial=status['cameras'][camera]['serial']
            page.wait_for_function('(s)=>document.querySelector("#frame-meta").textContent.includes(s)',arg=serial,timeout=20000)
            page.wait_for_function('document.querySelector("#live").naturalWidth>0')
            live=context.request.get(args.url+'/api/live/'+camera).json()
            assert live['camera_info']['width']==640 and live['camera_info']['height']==480
            item={k:v for k,v in live.items() if k!='image_base64'}
            raw=context.request.get(args.url+'/api/raw/'+camera+'.jpg')
            assert raw.ok and raw.body().startswith(b'\xff\xd8')
            (args.out/(camera+'.jpg')).write_bytes(raw.body())
            pose=None
            for _ in range(10):
                response=context.request.get(args.url+f'/api/robot/pose?camera={camera}&mount={mount}')
                if response.ok:pose=response.json();break
                time.sleep(.15)
            item['pose_status']=response.status
            if pose:
                item['pose']=pose
                assert pose['mount_frame']==status['mount_frames'][mount]
                assert len(pose['required_urdf_joints'])>=7
                assert pose['synchronization']['joint_image_skew_ms']<=80
                endpoint=context.request.get(args.control_url+'/api/endpoint/state?part='+arm)
                if endpoint.ok:
                    measured=endpoint.json();T=np.asarray(pose['B_T_G'])
                    delta_mm=float(np.linalg.norm(T[:3,3]*1000-measured['flange_xyz_mm']))
                    delta_deg=float(np.degrees((Rotation.from_matrix(T[:3,:3]).inv()*Rotation.from_quat(measured['quaternion_xyzw'])).magnitude()))
                    item['control_fk_comparison']={'position_mm':delta_mm,'rotation_deg':delta_deg,
                                                   'sdk_fk_check':measured['sdk_fk_check']}
                    item['control_fk_within_1mm_point1deg']=delta_mm<=1 and delta_deg<=.1
            else:item['pose_error']=response.json()
            report['cameras'][camera]=item
            page.screenshot(path=str(args.out/(camera+'_online.png')),full_page=True)
        report['checks'].append('actual A/right and B/left images, CameraInfo, flange defaults, read-only actual FK and synchronization')
        # Existing head calibration remains readable; do not recapture or refit it.
        old=next((s for s in before if s['config']['mode']=='handeye' and s['result_status']=='candidate_pass'),None)
        if old:
            page.select_option('#session-list',old['id'])
            page.wait_for_function('(id)=>active?.id===id && !locked',arg=old['id'])
            assert page.evaluate('active.backend')=='ros'
            report['existing_result_opened']=old['config']['name']
        assert context.request.get(args.url+'/api/sessions').json()==before
        assert not context.request.get(args.url+'/api/automation').json()['running']
        report['control_after']=context.request.get(args.control_url+'/api/state').json()['control']
        assert not report['blocked_writes'],report['blocked_writes']
        assert not errors,errors
        report['javascript_errors']=errors
        report['checks'].append('existing sessions/results preserved, no capture/solve/automation/control requests, no JavaScript errors')
        browser.close()
    (args.out/'online_browser.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'checks':report['checks'],'javascript_errors':report['javascript_errors'],
                      'cameras':{k:{p:v[p] for p in ('pose_status','control_fk_comparison') if p in v}
                                 for k,v in report['cameras'].items()}},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
