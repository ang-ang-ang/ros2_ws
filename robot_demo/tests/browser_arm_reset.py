"""Ready-pose console acceptance. Actuator requests permitted exclusively on MOCK."""
import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8018')
    parser.add_argument('--backend', choices=['mock', 'ros'], default='mock')
    parser.add_argument('--token-file', type=Path, default=Path('robot_demo/.api-token'))
    parser.add_argument('--out', type=Path, default=Path('robot_demo/artifacts/arm_ready_20261223/browser_mock'))
    args = parser.parse_args(); args.out.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(headless=True, args=['--no-proxy-server'])
        context = browser.new_context(viewport={'width': 1600, 'height': 1000})
        assert context.request.get(args.url+'/healthz').json()['backend'] == args.backend
        page = context.new_page(); errors = []; writes = []
        page.on('pageerror', lambda error: errors.append(str(error)))
        def gate(route):
            request = route.request
            if request.method not in ('GET', 'HEAD'):
                path = request.url.split('/api/', 1)[-1]
                if args.backend == 'ros' and path not in ('session', 'arm-reset/preview', 'perception/head/point'):
                    raise AssertionError('Real actuator request blocked: '+path)
                writes.append(path)
            route.continue_()
        page.route('**/api/**', gate)
        page.goto(args.url)
        page.fill('#token', args.token_file.read_text().strip()); page.click('#connect-button')
        page.wait_for_function('connected && state?.healthy')
        page.wait_for_function('!document.querySelector("#ar-preview").disabled')
        assert page.locator('#ar-execute').is_disabled()
        before = context.request.get(args.url+'/api/state').json()
        with page.expect_response('**/api/arm-reset/preview', timeout=30000) as response:
            page.click('#ar-preview')
        assert response.value.ok, response.value.text()
        plan = response.value.json()
        after = context.request.get(args.url+'/api/state').json()
        for part in before['parts']:
            assert max(abs(a-b) for a, b in zip(before['parts'][part]['degrees'], after['parts'][part]['degrees'])) < .2
        assert before['powered_mask'] == after['powered_mask']
        assert page.locator('#ar-details').get_attribute('open') is not None
        assert page.locator('#ar-execute').is_disabled() # no lease / no site confirmation
        page.locator('.arm-reset-panel').screenshot(path=str(args.out/'preview.png'))
        checks = ['preset + read-only full path preview, target angles and two projections, execution gated by lease/confirmation']
        if args.backend == 'mock':
            page.click('#acquire'); page.wait_for_function('lease?.automatic_power')
            page.check('#ar-confirm'); page.click('#ar-execute')
            page.wait_for_function('document.querySelector("#ar-status").textContent.includes("准备位实际到位")', timeout=60000)
            page.wait_for_function('!pending && !state.control.busy && !state.powered_mask')
            assert page.evaluate('state.control.leased && lease!==null')
            for part in ('l', 'r'):
                final = page.evaluate(f'state.parts.{part}.degrees')
                target = plan['stages'][0 if part == 'l' else 1]['target_deg']
                assert max(abs(a-b) for a, b in zip(final, target)) < .3
            assert page.locator('#ar-execute').is_disabled()
            page.wait_for_function('document.querySelector("#event-log").textContent.includes("手臂准备位分段实际到位")')
            checks.append('one job moves both arms sequentially to preset, progress + logs, completion powers off and retains lease')
            page.click('#ar-preview')
            page.wait_for_function('document.querySelector("#ar-status").textContent.includes("无需运动")')
            page.select_option('#ar-selection', 'l')
            assert page.locator('#ar-confirm').is_disabled() and page.locator('#ar-execute').is_disabled()
            page.click('#acquire'); page.wait_for_function('!lease && !state.control.stopping')
            checks.append('already-ready no-op, range change invalidates preview, lease release')
        page.locator('.control-sidebar').evaluate('(e)=>e.scrollTop=0')
        page.screenshot(path=str(args.out/'console.png'))
        page.set_viewport_size({'width': 390, 'height': 844}); page.wait_for_timeout(200)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        page.locator('.arm-reset-panel').screenshot(path=str(args.out/'mobile.png'))
        assert not errors, errors
        report = {'backend': args.backend, 'hardware_motion_performed': False, 'segments': plan['segment_count'],
                  'javascript_errors': errors, 'writes': writes, 'checks': checks}
        (args.out/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        print(json.dumps(report, ensure_ascii=False, indent=2)); browser.close()


if __name__ == '__main__': main()
