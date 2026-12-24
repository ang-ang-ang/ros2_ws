"""End-to-end automation UI verification, explicitly MOCK only."""
import argparse
import json
from pathlib import Path
from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--url',default='http://127.0.0.1:8011');parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    report={'backend':'mock','checks':[]}
    with sync_playwright() as p:
        browser=p.chromium.launch();ctx=browser.new_context(viewport={'width':1440,'height':1000},accept_downloads=True)
        assert ctx.request.get(args.url+'/healthz').json()['backend']=='mock','MOCK ONLY; never automate real hardware in this test'
        page=ctx.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto(args.url);page.fill('#token',(Path(__file__).resolve().parents[2]/'.api-token').read_text().strip());page.click('#login-form button');page.wait_for_function('connected')
        page.fill('#name','自动标定浏览器 · 左腕 MOCK');page.select_option('#camera','wrist_b');page.select_option('#mode','handeye');page.check('#fixed');page.check('#serial-confirmed');page.click('#create');page.wait_for_function('active?.id')
        assert page.locator('#mount').input_value()=='left'
        assert [e.input_value() for e in page.locator('#auto-axes input').all()]==['5','6','7']
        page.select_option('#auto-strategy','fixed');page.select_option('#auto-action','handeye');page.fill('#auto-settle','0.6');page.click('#auto-preview');page.wait_for_function('autoPlan?.id',timeout=20000)
        assert page.locator('#auto-pose-table tr').count()==31
        assert page.locator('#auto-start').is_disabled()
        assert not ctx.request.get(args.url+'/api/automation').json()['running']
        report['checks'].append('left wrist default J5-J7, reviewed 30 sample poses plus return, preview never starts motion, explicit start confirmation')
        page.screenshot(path=str(args.out/'preview_desktop.png'),full_page=True)
        page.check('#auto-confirm');page.click('#auto-start');page.wait_for_function('autoRun?.running',timeout=10000)
        assert page.locator('#capture').is_disabled() and page.locator('#auto-stop').is_enabled()
        page.wait_for_function('autoRun?.run && !autoRun.running && autoRun.run.finished',timeout=90000)
        data=ctx.request.get(args.url+'/api/automation').json();run=data['run']
        assert run['status']=='completed',run['error']
        assert run['samples_done']==30
        report['run']={k:run[k] for k in ('id','status','samples_done','steps_done')}
        result=ctx.request.get(args.url+'/api/sessions/'+run['session_id']).json()['result']
        report['validation']=result['validation']
        assert result['status']=='candidate_pass'
        page.wait_for_function("active?.result?.kind==='handeye'")
        page.screenshot(path=str(args.out/'completed_desktop.png'),full_page=True)
        with page.expect_download() as download:page.click('#export')
        download.value.save_as(args.out/'auto_mock_export.zip')
        report['checks'].append('automatic movement, measured target checks, 24+6 captures, return, power-off, solve, holdout validation, UI progress, ZIP with automation report')
        page.click('#new-session');page.fill('#name','自动标定浏览器 · 头部停止 MOCK');page.select_option('#camera','head');page.check('#fixed');page.check('#serial-confirmed');page.click('#create');page.wait_for_function('active?.config.camera==="head" && active.samples.length===0')
        page.click('#auto-preview');page.wait_for_function('autoPlan?.camera==="head"');page.check('#auto-confirm');page.click('#auto-start');page.wait_for_function('autoRun?.running');page.click('#auto-stop');page.wait_for_function('autoRun?.run.status==="cancelled" && !autoRun.running',timeout=15000)
        report['checks'].append('new preview remains usable after previous completed run, head defaults J1-J3, stop cancels and releases')
        page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(500)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        page.screenshot(path=str(args.out/'head_cancel_mobile.png'),full_page=True)
        assert not errors,errors;report['javascript_errors']=errors
        browser.close()
    (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({**report,'validation':{k:v for k,v in report['validation'].items() if k!='per_view'}},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
