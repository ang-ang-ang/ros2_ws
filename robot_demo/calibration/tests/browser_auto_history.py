"""MOCK-only regression: restored terminal tasks cannot hide preview errors."""
import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8014')
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    old={'running':False,'run':{'id':'restored-old-run','session_id':'f'*32,'created':1797489579.,
        'status':'cancelled','stage':'用户停止自动标定','error':'用户停止自动标定',
        'samples_done':28,'steps_done':170,'plan':{'trajectory':{'sample_count':30,'command_count':193}},'events':[]}}
    limit='采样幅度触及软限位的 1° 余量：J2 当前 -19.425°；幅度不超过 ±6.57°'
    report={'backend':'mock','hardware_commands_sent':False,'checks':[]}
    with sync_playwright() as pw:
        browser=pw.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=browser.new_context(viewport={'width':1440,'height':1000})
        assert context.request.get(args.url+'/healthz').json()['backend']=='mock'
        page=context.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        page.route('**/api/automation',lambda route:route.fulfill(json=old))
        page.goto(args.url)
        page.fill('#token',(Path(__file__).resolve().parents[2]/'.api-token').read_text().strip())
        page.click('#login-form button');page.wait_for_function('connected && !locked')
        page.select_option('#auto-strategy','fixed');page.select_option('#mode','handeye');page.fill('#name','历史状态隔离 · MOCK')
        page.check('#fixed');page.check('#serial-confirmed');page.click('#create')
        page.wait_for_function('active?.id && !locked')
        page.wait_for_function("!document.querySelector('#auto-history').classList.contains('hidden')")
        assert page.inner_text('#auto-badge')=='待预览'
        assert page.locator('#auto-progress').evaluate('(e)=>e.value')==0
        assert '历史任务' in page.text_content('#auto-history-summary')
        page.route('**/api/automation/preview',lambda route:route.fulfill(status=422,json={'detail':limit}))
        page.click('#auto-preview');page.wait_for_function("document.querySelector('#auto-message').textContent.includes('6.57')")
        page.wait_for_timeout(2500)
        assert page.inner_text('#auto-message')==limit
        assert page.inner_text('#auto-badge')=='预览未通过'
        assert page.is_disabled('#auto-start')
        report['checks'].append('foreign restored cancelled 28/30 is history; preview limit error survives repeated polls')
        page.screenshot(path=str(args.out/'preview_limit_error.png'),full_page=True)
        # Even an earlier terminal run in the same empty session cannot overwrite
        # the current attempt's validation error.
        old['run']['session_id']=page.evaluate('active.id')
        page.click('#auto-preview');page.wait_for_timeout(2500)
        assert page.inner_text('#auto-message')==limit
        page.unroute('**/api/automation/preview')
        page.click('#auto-preview');page.wait_for_function('autoPlan?.id')
        page.check('#auto-confirm');page.wait_for_timeout(2500)
        assert not page.is_disabled('#auto-start')
        assert page.inner_text('#auto-badge')=='预览通过 · 待确认'
        report['checks'].append('same-session old terminal record preserves failure and successful confirmed preview')
        page.evaluate('autoPlan.expires=Date.now()/1000-1')
        page.wait_for_function("document.querySelector('#auto-eligibility').textContent.includes('超过 5 分钟')")
        assert page.is_disabled('#auto-start')
        page.click('#capture');page.wait_for_function('active.samples.length===1 && !locked')
        assert page.is_disabled('#auto-preview')
        assert '已有 1 个样本' in page.inner_text('#auto-eligibility')
        page.click('#new-session');page.wait_for_function('!active')
        assert page.locator('#auto-progress').evaluate('(e)=>e.value')==0
        assert '先建立空' in page.inner_text('#auto-eligibility')
        old['running']=True;old['run']['status']='running'
        page.wait_for_function('autoRun?.running')
        assert page.is_disabled('#new-session') and not page.is_disabled('#auto-stop')
        old['running']=False;old['run']['status']='cancelled'
        page.wait_for_function('!autoRun?.running')
        assert page.inner_text('#auto-badge')=='未建立会话'
        assert not page.is_disabled('#new-session')
        report['checks'].append('expired preview and nonempty/no-session gates have explicit reasons; no starts requested')
        report['checks'].append('live foreign run still locks controls and clears its live status on termination')
        assert not errors,errors
        report['javascript_errors']=errors;browser.close()
    (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
