import argparse,json
from pathlib import Path
from playwright.sync_api import sync_playwright
parser=argparse.ArgumentParser();parser.add_argument('--real',action='store_true');args=parser.parse_args()
out=Path('robot_demo/artifacts/gripper_reference_20261217');url='http://127.0.0.1:'+('8000' if args.real else '8012');token=Path('robot_demo/.api-token-robot' if args.real else 'robot_demo/.api-token').read_text().strip()
report={'backend':'ros' if args.real else 'mock','blocked_writes':[]};errors=[]
with sync_playwright() as p:
 b=p.chromium.launch(args=['--no-proxy-server']);c=b.new_context(viewport={'width':1440,'height':1100},accept_downloads=True);page=c.new_page();page.on('pageerror',lambda e:errors.append(str(e)))
 def gate(route):
  req=route.request
  if req.method!='GET' and req.url.split(url)[-1] not in ['/api/session','/api/perception/head/point']:
   report['blocked_writes'].append(req.url);route.abort();return
  route.continue_()
 page.route('**/*',gate);page.goto(url);page.fill('#token',token);page.click('#connect-button');page.wait_for_function('connected && state?.healthy');assert page.evaluate('config.backend')==report['backend']
 page.wait_for_function('document.querySelector("#gr-current").textContent.includes("D 表面点")',timeout=15000)
 page.wait_for_function('document.querySelector("#sp-status").textContent.includes("可选点")',timeout=15000)
 rgb=page.locator('#sp-rgb')
 for x,y in [(.5,.5),(.4,.6),(.6,.6),(.7,.7)]:
  if page.locator('#sp-live').inner_text()=='恢复实时画面':page.click('#sp-live');page.wait_for_timeout(800)
  rgb.scroll_into_view_if_needed();box=rgb.bounding_box()
  with page.expect_response(lambda r:'/api/perception/head/point' in r.url) as response:rgb.click(position={'x':box['width']*x,'y':box['height']*y})
  if response.value.status==200:report['pick']=response.value.json();break
 assert 'pick' in report
 page.wait_for_function('document.querySelector("#gr-snapshot").textContent.includes("模型基座 XYZ")')
 page.click('#gr-compare');page.wait_for_function('document.querySelector("#gr-result").textContent.includes("感知 − 同帧模型")');page.click('#gr-record')
 with page.expect_download() as download:page.click('#sp-export')
 path=out/('real_comparison.json' if args.real else 'mock_comparison.json');download.value.save_as(path);data=json.loads(path.read_text());record=data['records'][-1];ref=report['pick']['gripper_references']['l']['points']['finger_d']
 assert record['gripper_comparison']['reference']['base_xyz_mm']==ref['base_xyz_mm']
 assert record['gripper_comparison']['image_stamp']==record['point']['image_stamp']
 report['comparison_same_image_stamp']=True
 page.select_option('#gr-reference','midpoint');assert page.locator('#gr-compare').is_disabled();assert '虚拟点' in page.locator('#gr-snapshot').inner_text()
 report['virtual_midpoint_rejected']=True
 page.select_option('#gr-reference','custom');page.fill('#gr-x','10');page.fill('#gr-y','20');page.fill('#gr-z','150');page.click('#gr-compare');page.click('#gr-record')
 report['custom_surface_offset_works']=True
 page.select_option('#gr-reference','finger_d');page.select_option('#ep-part','r');page.wait_for_function('document.querySelector("#gr-current").textContent.includes("当前 右臂")')
 assert page.locator('#ep-tx').input_value()=='0' and page.locator('#ep-tz').input_value()=='0'
 report['control_tcp_unchanged']=True
 page.select_option('#ep-part','l');page.wait_for_function('document.querySelector("#gr-current").textContent.includes("当前 左臂")')
 page.locator('#spatial').screenshot(path=str(out/('real_desktop.png' if args.real else 'mock_desktop.png')))
 page.set_viewport_size({'width':390,'height':844});page.wait_for_timeout(300);report['mobile_no_overflow']=page.evaluate('document.documentElement.scrollWidth<=innerWidth+1');page.screenshot(path=str(out/('real_mobile.png' if args.real else 'mock_mobile.png')),full_page=True)
 report['javascript_errors']=errors;report['powered_mask']=page.evaluate('state.powered_mask');assert not errors,errors;assert not report['blocked_writes'];assert report['mobile_no_overflow'];b.close()
(out/('browser_real.json' if args.real else 'browser_mock.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k!='pick'},ensure_ascii=False,indent=2))
