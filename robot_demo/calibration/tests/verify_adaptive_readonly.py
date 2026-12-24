"""Real page verification: GETs and non-actuating previews only; never starts."""
import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8001')
    parser.add_argument('--session-id',required=True,help='Existing empty head session; this script creates no data')
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    token=(Path(__file__).resolve().parents[2]/'.api-token-robot').read_text().strip()
    report={'hardware_commands_sent':False,'sessions_created':False,'blocked_writes':[],'previews':[]}
    with sync_playwright() as pw:
        browser=pw.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=browser.new_context(viewport={'width':1440,'height':1000},extra_http_headers={'Authorization':'Bearer '+token})
        health=context.request.get(args.url+'/healthz').json()
        assert health['backend']=='ros' and 'adaptive_visual_coverage' in health['features']
        session=context.request.get(args.url+'/api/sessions/'+args.session_id).json()
        assert not session['samples'] and session['config']['camera']=='head'
        before=context.request.get('http://127.0.0.1:8000/api/state').json()
        page=context.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        def gate(route):
            path=route.request.url.split('/api/',1)[-1].split('?',1)[0]
            if route.request.method not in ('GET','HEAD') and path not in ('session','automation/preview'):
                report['blocked_writes'].append({'path':path,'method':route.request.method});route.abort()
            else:route.continue_()
        page.route('**/api/**',gate)
        page.goto(args.url);page.wait_for_function('connected&&!locked')
        page.select_option('#session-list',args.session_id)
        page.wait_for_function('(id)=>active?.id===id&&!locked',arg=args.session_id)
        assert page.input_value('#auto-strategy')=='adaptive'
        page.wait_for_function('document.querySelector("#corner-count").textContent.includes("40")',timeout=20000)
        for grid in (3,4):
            page.select_option('#auto-grid',str(grid));page.click('#auto-preview')
            page.wait_for_function('autoPlan?.id||autoPanelState==="preview_error"',timeout=30000)
            item={'grid_size':grid,'message':page.inner_text('#auto-message')}
            if page.evaluate('!!autoPlan'):
                item['policy']=page.evaluate('autoPlan.trajectory.adaptive')
                assert not page.evaluate('autoPlan.trajectory.steps.length')
                assert item['policy']['model_kind']=='calibrated_head'
                assert page.is_disabled('#auto-start') and not page.is_checked('#auto-confirm')
                item['passed']=True
            else:item['passed']=False
            report['previews'].append(item)
            page.locator('#adaptive-options').screenshot(path=str(args.out/f'head_grid_{grid}.png'))
        page.locator('#auto-message').scroll_into_view_if_needed();page.screenshot(path=str(args.out/'online_adaptive.png'))
        page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(300)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        after=context.request.get('http://127.0.0.1:8000/api/state').json()
        report['control_before']={k:before[k] for k in ('healthy','powered_mask')}
        report['control_after']={k:after[k] for k in ('healthy','powered_mask')}
        for key,value in [('control_before',before),('control_after',after)]:report[key]['leased']=value['control']['leased']
        assert report['control_before']==report['control_after']
        assert not context.request.get(args.url+'/api/automation').json()['running']
        assert not context.request.get(args.url+'/api/sessions/'+args.session_id).json()['samples']
        assert not errors and not report['blocked_writes'],(errors,report['blocked_writes'])
        report['javascript_errors']=errors;browser.close()
    (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({**report,'previews':[{k:v for k,v in x.items() if k!='policy'} for x in report['previews']]},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
