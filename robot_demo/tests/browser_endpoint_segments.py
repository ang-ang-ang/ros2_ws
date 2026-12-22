"""Real browser segmented PTP check; motion is permitted ONLY on mock."""
import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--url',default='http://127.0.0.1:8012')
    parser.add_argument('--token-file',type=Path,default=Path('robot_demo/.api-token'))
    parser.add_argument('--out',type=Path,default=Path('robot_demo/artifacts/endpoint_segments_20261218'))
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    errors=[]
    with sync_playwright() as pw:
        browser=pw.chromium.launch(args=['--no-proxy-server'])
        page=browser.new_page(viewport={'width':1440,'height':1100})
        page.on('pageerror',lambda error:errors.append(str(error)))
        # Compile in the browser's JS engine (the system Node is too old for ?. / ??).
        for path in ('robot_demo/static/app.js','robot_demo/static/spatial.js'):
            page.evaluate('(source)=>{new Function(source)}',Path(path).read_text())
        page.goto(args.url)
        page.fill('#token',args.token_file.read_text().strip());page.click('#connect-button')
        page.wait_for_function('connected && state?.healthy')
        config=page.evaluate('config')
        assert config['backend']=='mock','Refusing motion: backend is not MOCK'
        page.click('#endpoint-mode')
        assert config['endpoint_max_distance_mm']==100 and config['endpoint_max_request_distance_mm']==300
        for axis,value in zip('xyz',[0,-120,0]):page.fill('#ep-'+axis,str(value))
        with page.expect_response('**/api/endpoint/preview',timeout=45000) as response:page.click('#ep-preview')
        assert response.value.ok,response.value.text()
        plan=response.value.json();assert plan['segment_count']>1
        page.wait_for_function('document.querySelector("#ep-plan-summary").textContent.includes("每段 ≤100 mm")')
        page.click('#acquire')
        page.wait_for_function('lease !== null')
        page.check('#ep-confirm')
        page.evaluate('''()=>{window.segmentProgress=[];new MutationObserver(()=>segmentProgress.push(document.querySelector('#ep-status').textContent)).observe(document.querySelector('#ep-status'),{childList:true,subtree:true});}''')
        page.click('#ep-execute')
        page.wait_for_function('document.querySelector("#ep-status").textContent.startsWith("全部 ")',timeout=45000)
        report=page.evaluate('fetch("/api/endpoint/last-report").then(r=>r.json())')['report']
        assert report['endpoint_verified'] and report['completed_segments']==plan['segment_count']
        assert all(s['endpoint_verified'] for s in report['segments'])
        progress=page.evaluate('segmentProgress')
        assert any('末端分段执行' in text for text in progress)
        page.locator('#ep-path').screenshot(path=str(args.out/'mock_segment_path.png'))
        page.click('#acquire')
        page.wait_for_function('!state.powered_mask && !state.control.leased && !state.control.stopping')
        page.set_viewport_size({'width':390,'height':844})
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors,errors
        result={'backend':'mock','segment_count':plan['segment_count'],'plan':plan,
                'report':report,'progress':progress,'javascript_errors':errors,'powered_mask':0}
        (args.out/'browser_mock.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps({'segment_count':plan['segment_count'],'completed_segments':report['completed_segments'],
                          'position_error_mm':report['position_error_mm'],'javascript_errors':errors,'powered_mask':0}))
        browser.close()


if __name__=='__main__':main()
