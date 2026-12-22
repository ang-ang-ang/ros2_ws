"""Run against an already running MOCK workbench; never captures real hardware."""
import argparse
import json
from pathlib import Path
import time

from playwright.sync_api import sync_playwright


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--url', default='http://127.0.0.1:8011')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    token = (Path(__file__).resolve().parents[2]/'.api-token').read_text().strip()
    report = {'backend': 'mock', 'checks': [], 'results': {}}
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True,args=['--no-proxy-server'])
        context = browser.new_context(viewport={'width': 1440, 'height': 1000}, accept_downloads=True)
        page = context.new_page()
        errors = []
        page.on('pageerror', lambda err: errors.append(str(err)))
        page.goto(args.url)
        page.locator('#token').fill(token)
        page.locator('#login-form button').click()
        page.wait_for_selector('#login', state='hidden')
        assert context.request.get(args.url+'/healthz').json()['backend'] == 'mock', 'MOCK only'
        assert [page.input_value('#'+i) for i in ('columns', 'rows', 'square')] == ['8','5','100']
        page.wait_for_function("document.querySelector('#live').naturalWidth === 640")
        page.wait_for_function("[...document.querySelectorAll('.camera-card img')].length === 3 && [...document.querySelectorAll('.camera-card img')].every(i=>i.naturalWidth>0)")
        report['checks'].append('login, board defaults, 3 cameras, original-size corner preview')

        def api(path, data=None):
            response = context.request.post(args.url+path, data=data) if data is not None else context.request.get(args.url+path)
            assert response.ok, (path, response.status, response.text()[:300])
            return response.json()

        def collect(ident, start=0, count=36):
            for i in range(start,count):
                api('/api/mock/advance', {})
                api(f'/api/sessions/{ident}/capture', {'role': 'train' if i<28 else 'validation'})

        def solve_ui(ident, action):
            page.locator('#session-list').select_option(ident)
            page.wait_for_function('(id)=>active?.id===id', arg=ident)
            page.locator(f'[data-action="{action}"]').click()
            page.wait_for_function('active?.result && !solving', timeout=90000)
            r=api('/api/sessions/'+ident)['result']
            assert r['status']=='candidate_pass' and not r['stale'], r
            assert page.locator('#result-summary .result-metric').count()>=3
            return r

        page.locator('#name').fill('浏览器验收 · 内参 MOCK')
        page.locator('#serial-confirmed').check()
        page.locator('#create').click()
        page.wait_for_function('active?.id')
        ident = page.evaluate('active.id')
        page.locator('#capture').click()
        page.wait_for_function('active?.samples.length===1')
        collect(ident,1)
        page.reload()
        page.wait_for_function('connected')
        r=solve_ui(ident,'fit_intrinsics')
        report['results']['intrinsics']={'training_rms_px':r['training_rms_px'], 'validation_max_px':r['validation']['max_px']}
        page.screenshot(path=str(args.out/'intrinsics_desktop.png'),full_page=True)
        page.locator('#samples-body img').first.click()
        page.wait_for_selector('#sample-dialog[open]')
        assert page.locator('#sample-canvas').evaluate('(c)=>c.width')==640
        page.locator('#close-dialog').click()
        with page.expect_download() as download:
            page.locator('#export').click()
        download.value.save_as(args.out/'mock_intrinsics_export.zip')
        page.locator('#samples-body button').first.click()
        page.wait_for_function('active?.result.stale')
        assert '过期' in page.locator('#result-status').inner_text()
        report['checks'].append('UI create/capture/fit/chart/raw modal/export, 36 samples, stale result after origin edit')

        config={'name':'浏览器验收 · 手眼 MOCK','camera':'wrist_a','mode':'handeye',
                'board':{'columns':8,'rows':5,'square_mm':100},'mount':'right',
                'serial_confirmed':True,'board_and_base_fixed':True}
        hand=api('/api/sessions',config)['id']
        collect(hand)
        page.reload(); page.wait_for_function('connected')
        r=solve_ui(hand,'handeye')
        report['results']['handeye']={k:r['validation'][k] for k in ('max_position_mm','max_rotation_deg')}
        page.screenshot(path=str(args.out/'handeye_desktop.png'),full_page=True)
        report['checks'].append('36 rendered-image + measured-pose MOCK handeye captures and independent validation')

        depth=api('/api/sessions',{'name':'浏览器验收 · 深度 MOCK','camera':'head','mode':'depth',
              'serial_confirmed':True,'depth_scale_m':.0001,'depth_scale_confirmed':True,
              'depth_reference_confirmed':True})['id']
        api(f'/api/sessions/{depth}/capture',{'expected_mm':650})
        page.reload();page.wait_for_function('connected')
        page.locator('#session-list').select_option(depth)
        page.wait_for_function('(id)=>active?.id===id',arg=depth)
        page.locator('[data-action="depth_validate"]').click()
        page.wait_for_function('active?.result && !solving')
        d=api('/api/sessions/'+depth)['result']
        assert d['kind']=='depth_validation' and abs(d['samples'][0]['median_z_mm']-650)<.01
        page.wait_for_function("document.querySelector('#live').src.startsWith('blob:') && document.querySelector('#live').naturalWidth===640")
        report['checks'].append('16-bit depth capture, ROI, known optical-Z, validation UI')
        page.set_viewport_size({'width':390,'height':844})
        page.wait_for_timeout(500)
        assert page.locator('#roi-overlay').evaluate('(c)=>c.width>0 && c.height>0')
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1'), 'mobile horizontal overflow'
        page.screenshot(path=str(args.out/'depth_mobile.png'),full_page=True)
        report['checks'].append('390px mobile layout without page overflow, saved sessions restored after reload')
        assert not errors, errors
        report['javascript_errors']=errors
        browser.close()
    (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
