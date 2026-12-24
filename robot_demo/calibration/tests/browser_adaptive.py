"""Adaptive coverage UI and full run, against a local MOCK service only."""
import argparse
import json
from pathlib import Path
from zipfile import ZipFile

from playwright.sync_api import sync_playwright


def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--url',default='http://127.0.0.1:8014');parser.add_argument('--out',type=Path,required=True)
 args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
 token=(Path(__file__).resolve().parents[2]/'.api-token').read_text().strip()
 report={'backend':'mock','hardware_commands_sent':False,'checks':[]}
 with sync_playwright() as pw:
  browser=pw.chromium.launch(headless=True,args=['--no-proxy-server']);context=browser.new_context(viewport={'width':1440,'height':1000},accept_downloads=True)
  assert context.request.get(args.url+'/healthz').json()['backend']=='mock'
  page=context.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
  page.goto(args.url);page.fill('#token',token);page.click('#login-form button');page.wait_for_function('connected&&!locked')
  assert page.input_value('#auto-strategy')=='adaptive' and page.input_value('#auto-speed')=='3'
  page.select_option('#mode','handeye');page.fill('#name','视觉自适应 · 16宫格 MOCK');page.check('#fixed');page.check('#serial-confirmed');page.click('#create')
  page.wait_for_function('active?.id&&!locked');ident=page.evaluate('active.id')
  page.select_option('#auto-grid','4');page.fill('#auto-train','12');page.fill('#auto-validation','3');page.fill('#auto-settle','0.4')
  page.locator('[data-auto-speed="5"]').click();assert page.input_value('#auto-speed')=='5'
  page.click('#auto-preview');page.wait_for_function('autoPlan?.trajectory.strategy==="adaptive"',timeout=30000)
  assert '动态' in page.inner_text('#auto-plan-summary')
  assert '4×4' in page.inner_text('#adaptive-grid-title')
  assert not page.evaluate('autoPlan.trajectory.steps.length')
  assert page.is_disabled('#auto-start')
  page.screenshot(path=str(args.out/'adaptive_preview.png'),full_page=True)
  report['preview']=page.evaluate('autoPlan.trajectory.adaptive')
  page.check('#auto-confirm');page.click('#auto-start');page.wait_for_function('autoRun?.running')
  assert page.is_disabled('#auto-strategy') and page.is_disabled('#capture')
  page.wait_for_function('autoRun?.run?.finished&&!autoRun.running',timeout=180000)
  record=context.request.get(args.url+'/api/automation').json()['run']
  assert record['status'] in ['completed','needs_review'],record['error']
  assert record['samples_done']==15,record.get('adaptive',{}).get('warning')
  page.wait_for_function('active?.samples.length===15')
  s=context.request.get(args.url+'/api/sessions/'+ident).json()
  assert len(s['adaptive_collection']['coverage']['groups']['train']['sample_hits'])==16
  assert s['rgbd_summary']['paired']==15
  report['run']={k:record[k] for k in ['status','samples_done','steps_done']}
  report['coverage']=record['adaptive']['coverage'];report['warning']=record['adaptive']['warning']
  with page.expect_download() as event:page.click('#export')
  archive=args.out/'adaptive_rgbd.zip';event.value.save_as(archive)
  with ZipFile(archive) as z:
   stored=json.loads(z.read('session.json'));assert stored['adaptive_collection']['run_id']==record['id']
   assert len(json.loads(z.read('rgbd_manifest.json'))['pairs'])==15
  page.screenshot(path=str(args.out/'adaptive_complete.png'),full_page=True)
  page.reload();page.wait_for_function('connected&&!locked');page.select_option('#session-list',ident)
  page.wait_for_function('active?.adaptive_collection')
  assert '4×4' in page.inner_text('#adaptive-grid-title')
  page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(500)
  assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
  page.screenshot(path=str(args.out/'adaptive_mobile.png'),full_page=True)
  assert not errors,errors;report['javascript_errors']=errors
  report['checks']=['adaptive 3/4 grid and 1/3/5 speed controls','reviewed envelope and confirmation gate','live feedback selection, held-out capture, RGB-D export','session memory restored after reload; mobile layout']
  browser.close()
 (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
 print(json.dumps({k:v for k,v in report.items() if k!='preview'},ensure_ascii=False,indent=2))
if __name__=='__main__':main()
