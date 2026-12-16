"""Read-only CLI by default; RobotClient also exposes explicit control methods."""
import argparse
import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path

import httpx
from websockets.asyncio.client import connect


class RobotClient:
    def __init__(self, url, token):
        self.url = url.rstrip('/')
        self.headers = {'Authorization': 'Bearer '+token}
        self.http = httpx.AsyncClient(base_url=self.url, headers=self.headers, timeout=10)
        self.lease_id = None
        self.heartbeat_task = None
        self.control_error = None

    async def request(self, method, path, body=None):
        headers = {'X-Control-Lease': self.lease_id} if self.lease_id else {}
        response = await self.http.request(method, path, json=body, headers=headers)
        if response.is_error:
            raise RuntimeError(f'{response.status_code}: {response.text}')
        return response.json()

    async def state(self): return await self.request('GET', '/api/state')

    async def states(self):
        ws_url = self.url.replace('https://','wss://',1).replace('http://','ws://',1)+'/ws/state'
        async with connect(ws_url, additional_headers=self.headers, max_size=2**20) as ws:
            async for message in ws: yield json.loads(message)

    async def save_image(self, camera, path):
        response = await self.http.get(f'/api/cameras/{camera}/snapshot.jpg')
        response.raise_for_status()
        path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
        await asyncio.to_thread(path.write_bytes, response.content)
        return path

    async def _heartbeat(self):
        try:
            while True:
                await asyncio.sleep(1)
                await self.request('POST', '/api/control/heartbeat')
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.control_error = str(exc)
            self.lease_id = None

    @asynccontextmanager
    async def control(self, owner='Python client'):
        if self.lease_id: raise RuntimeError('当前客户端已持有控制权')
        lease = await self.request('POST', '/api/control/lease', {'owner': owner})
        self.lease_id = lease['id']; self.control_error = None
        self.heartbeat_task = asyncio.create_task(self._heartbeat())
        try: yield self
        finally:
            self.heartbeat_task.cancel()
            await asyncio.gather(self.heartbeat_task, return_exceptions=True)
            try:
                if self.lease_id: await self.request('DELETE', '/api/control/lease')
            finally: self.lease_id = None

    async def _command(self, kind, body=None, timeout=45):
        if self.control_error: raise RuntimeError(self.control_error)
        if not self.lease_id: raise RuntimeError('请使用 async with client.control() 接管控制')
        job = await self.request('POST', '/api/control/'+kind, body)
        async with asyncio.timeout(timeout):
            while job['status'] in ('queued','running'):
                await asyncio.sleep(.1)
                job = await self.request('GET', '/api/jobs/'+job['id'])
        if job['status'] != 'succeeded': raise RuntimeError(job['error'])
        return job

    async def power_on(self, part): return await self._command('power-on', {'part': part})
    async def power_off(self): return await self._command('power-off')
    async def jog(self, part, axis, delta_deg, speed_scale=.01):
        return await self._command('jog', dict(part=part, axis=axis, delta_deg=delta_deg, speed_scale=speed_scale), timeout=900)
    async def preview_lift(self, height_cm):
        response = await self.http.post('/api/waist/preview', json={'height_cm': height_cm}, timeout=120)
        response.raise_for_status()
        return response.json()
    async def lift(self, height_cm, speed_scale=.01):
        return await self._command('lift', dict(height_cm=height_cm, speed_scale=speed_scale), timeout=6000)
    async def stop(self):
        result = await self.request('POST', '/api/control/stop')
        self.lease_id = None
        return result
    async def close(self): await self.http.aclose()
    async def __aenter__(self): return self
    async def __aexit__(self, *args): await self.close()


async def receive(args):
    token = args.token_file.read_text().strip()
    async with RobotClient(args.url, token) as client:
        config = await client.request('GET','/api/config')
        print(json.dumps({'event':'connected','backend':config['backend'],'read_only':True},ensure_ascii=False),flush=True)
        count = 0
        async for state in client.states():
            count += 1
            summary = state if args.full else {
                'sequence':state['sequence'], 'healthy':state['healthy'],
                'powered_mask':state.get('powered_mask'),
                'joints_deg':{k:p['degrees'] for k,p in state.get('parts',{}).items()},
                'cameras':{k:v['available'] for k,v in state.get('cameras',{}).items()},
            }
            print(json.dumps(summary,ensure_ascii=False),flush=True)
            if args.save_images and (count == 1 or count % 10 == 0):
                for camera in config['cameras']:
                    try: await client.save_image(camera,args.save_images/(camera+'.jpg'))
                    except httpx.HTTPError as exc: print(json.dumps({'camera':camera,'error':str(exc)},ensure_ascii=False),flush=True)
            if args.count and count >= args.count: break


def main():
    parser = argparse.ArgumentParser(description='接收机器人 API 消息与三路 JPEG，不自动获取控制权')
    parser.add_argument('--url',default='http://127.0.0.1:8000')
    parser.add_argument('--token-file',type=Path,default=Path('robot_demo/.api-token'))
    parser.add_argument('--count',type=int,default=0,help='接收帧数，0 为持续运行')
    parser.add_argument('--save-images',type=Path)
    parser.add_argument('--full',action='store_true')
    args = parser.parse_args()
    try: asyncio.run(receive(args))
    except KeyboardInterrupt: pass


if __name__ == '__main__': main()
