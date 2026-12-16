"""Real browser checks. Motion clicks run ONLY against the labelled mock backend."""
import argparse
import asyncio
import json
from pathlib import Path

from playwright.async_api import async_playwright


async def run(args):
    token=args.token_file.read_text().strip()
    args.out.mkdir(parents=True,exist_ok=True)
    async with async_playwright() as pw:
        browser=await pw.chromium.launch(headless=True,args=['--no-sandbox'])
        page=await browser.new_page(viewport={'width':1500,'height':1100},device_scale_factor=1)
        errors=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        await page.goto(args.url,wait_until='domcontentloaded')
        await page.locator('#token').fill(token)
        await page.locator('#connect-button').click()
        await page.wait_for_function('document.querySelectorAll(".joint-row").length === 22')
        await page.wait_for_function('Array.from(document.querySelectorAll(".camera img")).every(i => i.naturalWidth > 0)',timeout=20000)
        config=await page.evaluate('fetch("/api/config").then(r=>r.json())')
        assert await page.locator('#step').get_attribute('max')=='10'
        assert await page.locator('#lift-cm').get_attribute('min')=='1'
        assert await page.locator('#lift-cm').get_attribute('max')=='30'
        motion=False
        if config['backend']=='mock' and not config['read_only']:
            await page.locator('#acquire').click()
            await page.wait_for_function('document.querySelector("#lease-state").textContent === "本页已接管"')
            await page.locator('[data-part="l"] .power-on').click()
            plus=page.locator('[data-part="l"] [data-axis="7"] .plus')
            await plus.wait_for()
            await page.wait_for_function('!document.querySelector("[data-part=l] [data-axis=\\"7\\"] .plus").disabled')
            await plus.click()
            await page.wait_for_function('document.querySelector("[data-part=l] [data-axis=\\"7\\"] .joint-angle span").textContent === "1.000"')
            await page.wait_for_function('!document.querySelector("[data-part=l] [data-axis=\\"7\\"] .minus").disabled')
            await page.locator('[data-step="10"]').click()
            await plus.click()
            await page.wait_for_function('document.querySelector("[data-part=l] [data-axis=\\"7\\"] .joint-angle span").textContent === "11.000"')
            await page.wait_for_function('!document.querySelector("[data-part=l] [data-axis=\\"7\\"] .minus").disabled')
            await page.locator('[data-step="1"]').click()
            await page.locator('[data-part="l"] [data-axis="7"] .minus').click()
            await page.wait_for_function('document.querySelector("[data-part=l] [data-axis=\\"7\\"] .joint-angle span").textContent === "10.000"')
            await page.locator('#stop').click()
            await page.wait_for_function('document.querySelector("#powered").textContent === "全部下电" && document.querySelector("#lease-state").textContent === "观察模式"')
            await page.wait_for_function('!document.querySelector("#acquire").disabled')
            await page.locator('[data-height="30"]').click()
            await page.locator('#lift-preview').click()
            await page.wait_for_function('document.querySelector("#lift-status").textContent.includes("路径检查通过")',timeout=30000)
            await page.locator('#acquire').click()
            await page.wait_for_function('!document.querySelector("#lift-execute").disabled')
            await page.locator('#lift-execute').click()
            await page.wait_for_function('document.querySelector("#lift-status").textContent.includes("抬升完成")',timeout=30000)
            await page.wait_for_function('document.querySelector("#powered").textContent === "全部下电"')
            await page.locator('#release').click()
            motion=True
        elif config['backend']=='ros':
            await page.locator('#lift-cm').fill('1')
            await page.locator('#lift-preview').click()
            await page.wait_for_function('document.querySelector("#lift-status").textContent.includes("路径检查通过")',timeout=30000)
        await page.screenshot(path=str(args.out/'desktop.png'),full_page=True)
        await page.set_viewport_size({'width':390,'height':844})
        await page.wait_for_timeout(300)
        assert await page.evaluate('document.documentElement.scrollWidth <= innerWidth'), 'mobile horizontal overflow'
        await page.screenshot(path=str(args.out/'mobile.png'),full_page=True)
        assert not errors,errors
        result={'backend':config['backend'],'joint_rows':await page.locator('.joint-row').count(),
                'three_images_loaded':True,'angle_max_deg':10,'lift_range_cm':[1,30],
                'mock_motion_clicks_passed':motion,'mock_30cm_lift_passed':motion,
                'hardware_motion_performed':False,'mobile_overflow':False,'javascript_errors':errors}
        (args.out/'browser_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(result,ensure_ascii=False))
        await browser.close()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--url',default='http://127.0.0.1:8010')
    p.add_argument('--token-file',type=Path,required=True)
    p.add_argument('--out',type=Path,default=Path('robot_demo/artifacts/browser_mock'))
    asyncio.run(run(p.parse_args()))
