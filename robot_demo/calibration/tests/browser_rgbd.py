"""Paired-depth UI acceptance against a local MOCK service only."""
import argparse
import io
import json
from pathlib import Path
from zipfile import ZipFile

import cv2
import numpy as np
from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8014')
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    token=(Path(__file__).resolve().parents[2]/'.api-token').read_text().strip()
    report={'backend':'mock','hardware_commands_sent':False,'checks':[]}
    with sync_playwright() as pw:
        browser=pw.chromium.launch(headless=True,args=['--no-proxy-server'])
        context=browser.new_context(viewport={'width':1440,'height':1000},accept_downloads=True)
        health=context.request.get(args.url+'/healthz').json()
        assert health['backend']=='mock' and 'paired_raw_depth_capture' in health['features']
        page=context.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto(args.url);page.fill('#token',token);page.click('#login-form button')
        page.wait_for_function('connected && !locked')
        for camera in ['head','wrist_a','wrist_b']:
            page.click('#new-session');page.select_option('#camera',camera)
            assert page.is_checked('#record-depth') and page.input_value('#rgbd-skew')=='80'
            page.fill('#name','RGB-D browser '+camera);page.check('#serial-confirmed');page.click('#create')
            page.wait_for_function('active?.id && !locked')
            assert page.is_disabled('#record-depth')
            page.click('#capture');page.wait_for_function('active?.samples.length===1 && !locked')
            assert '配对深度 1 / 1' in page.inner_text('#rgbd-summary')
            assert '16UC1' in page.inner_text('#samples-body')
            page.locator('#samples-body img').first.click()
            page.wait_for_selector('#sample-dialog[open]')
            page.wait_for_function("document.querySelector('#sample-depth-image').naturalWidth===640")
            assert '未对齐' in page.inner_text('#sample-depth-info')
            with page.expect_download() as event:page.click('#sample-depth-download')
            dest=args.out/(camera+'_depth.png');event.value.save_as(dest)
            depth=cv2.imread(str(dest),cv2.IMREAD_UNCHANGED)
            assert depth.dtype==np.uint16 and (depth==6500).all()
            if camera=='head':page.screenshot(path=str(args.out/'rgbd_sample_desktop.png'))
            page.click('#close-dialog')
            with page.expect_download() as event:page.click('#export')
            archive=args.out/(camera+'.zip');event.value.save_as(archive)
            with ZipFile(archive) as z:
                manifest=json.loads(z.read('rgbd_manifest.json'))
                assert len(manifest['pairs'])==1
                entry=manifest['pairs'][0]
                assert z.read(entry['depth_file'])==dest.read_bytes()
                assert len(z.read(entry['metadata_file']))>100
            report['checks'].append(camera+': defaults, timestamp pair, raw uint16 download, modal, complete ZIP')
        page.set_viewport_size({'width':390,'height':844})
        page.locator('#samples-body img').first.click()
        page.wait_for_selector('#sample-dialog[open]')
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        page.screenshot(path=str(args.out/'rgbd_sample_mobile.png'))
        page.click('#close-dialog');page.reload();page.wait_for_function('connected && !locked')
        page.click('#new-session');page.uncheck('#record-depth')
        page.fill('#name','RGB-only explicit option');page.check('#serial-confirmed');page.click('#create')
        page.wait_for_function('active?.id && !locked');page.click('#capture')
        page.wait_for_function('active?.samples.length===1 && !locked')
        assert not page.evaluate('!!active.samples[0].rgbd')
        assert '未采集' in page.inner_text('#samples-body')
        assert not errors,errors
        report.update(javascript_errors=errors)
        report['checks'].append('390px modal, explicit RGB-only option, no JavaScript errors')
        browser.close()
    (args.out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
