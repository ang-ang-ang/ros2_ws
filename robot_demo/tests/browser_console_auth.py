"""MOCK-only browser checks for delayed initial auth, re-login and credential isolation."""
import argparse
import asyncio
import json
from pathlib import Path

from playwright.async_api import async_playwright


async def run(args):
    async with async_playwright() as pw:
        browser=await pw.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=await browser.new_context()
        assert (await (await context.request.get(args.url+'/healthz')).json())['backend']=='mock'
        await context.add_cookies([{'name':'inex_session_ros','value':'preserved-other-backend','url':args.url,'httpOnly':True,'sameSite':'Strict'}])
        page=await context.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        first=True
        async def delayed_initial_config(route):
            nonlocal first
            if first:
                first=False;await asyncio.sleep(1)
                await route.fulfill(status=401,json={'detail':'synthetic delayed initial unauthorized response'})
            else:await route.continue_()
        await page.route('**/api/config',delayed_initial_config)
        await page.goto(args.url)
        token=args.token_file.read_text().strip()
        await page.fill('#token',token);await page.click('#connect-button')
        await page.wait_for_function('connected && state?.healthy',timeout=15000)
        cookies={x['name']:x['value'] for x in await context.cookies()}
        assert cookies['inex_session_mock']==token and cookies['inex_session_ros']=='preserved-other-backend'
        assert await page.evaluate('!lease && !state.powered_mask')
        # Force cookie expiry. The UI must ask for credentials instead of remaining stuck.
        await context.clear_cookies()
        await page.wait_for_function('!document.querySelector("#login-panel").classList.contains("hidden")',timeout=10000)
        await page.fill('#token',token);await page.click('#connect-button')
        await page.wait_for_function('connected && state?.healthy && document.querySelector("#login-panel").classList.contains("hidden")',timeout=15000)
        await page.evaluate('socket.close(1000,"synthetic reconnect")')
        await page.wait_for_function('!connected')
        await page.wait_for_function('connected && state?.healthy',timeout=15000)
        # A successful plan has its own measured start, even while live readback
        # for the newly selected arm is delayed or unavailable in the browser.
        await page.click('#endpoint-mode')
        async def delayed_endpoint(route):
            await route.fulfill(status=503,json={'detail':'synthetic delayed live endpoint'})
        await page.route('**/api/endpoint/state?*',delayed_endpoint)
        await page.select_option('#ep-part','r');await page.select_option('#ep-part','l')
        for axis,value in zip('xyz',(0,-2,0)):await page.fill('#ep-'+axis,str(value))
        async with page.expect_response('**/api/endpoint/preview') as event:await page.click('#ep-preview')
        response=await event.value;assert response.ok,await response.text()
        plan=await response.json();start=await page.inner_text('#ep-start')
        assert '等待' not in start and all(f'{v:.2f}' in start for v in plan['current']['xyz_mm'])
        await page.unroute('**/api/endpoint/state?*')
        assert await page.evaluate('!lease && !state.powered_mask')
        assert not errors,errors
        report={'backend':'mock','delayed_initial_401_recovered':True,'other_backend_cookie_preserved':True,
                'expired_cookie_relogin':True,'websocket_reconnect':True,'plan_start_independent_of_live_poll':True,
                'javascript_errors':errors,'hardware_motion_performed':False}
        args.out.parent.mkdir(exist_ok=True,parents=True);args.out.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(report,ensure_ascii=False));await browser.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--url',default='http://127.0.0.1:8019')
    parser.add_argument('--token-file',type=Path,default=Path('robot_demo/.api-token'))
    parser.add_argument('--out',type=Path,default=Path('robot_demo/artifacts/console_online_20261222/auth_browser.json'))
    asyncio.run(run(parser.parse_args()))
