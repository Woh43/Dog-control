#!/usr/bin/env python3
"""Temporary loopback-only TLS server. No ROS domain or production credentials."""
import asyncio
from contextlib import redirect_stdout
import importlib.util
import io
from pathlib import Path
import ssl
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from phone_lan import ASSETS, LanServer, _pairing_token, local_ip
from setup_phone_lan import prepare


class Settings(unittest.TestCase):
    def test_numeric_pin_requires_dedicated_hotspot_profile(self):
        with tempfile.TemporaryDirectory() as temp, patch('phone_lan.CONFIG', Path(temp)):
            host = '192.168.78.1'
            profile = Path(temp) / host
            profile.mkdir()
            for cfg in (profile, Path(temp)):
                token = cfg / 'pairing.txt'
                token.write_text('01234567\n')
                token.chmod(0o600)
            self.assertEqual(_pairing_token(host, profile), '01234567')
            for ip, cfg in ((host, Path(temp)), ('192.168.3.109', profile)):
                with self.assertRaises(ValueError):
                    _pairing_token(ip, cfg)
            for invalid in ('1234567', '123456789', '1234567a', '１２３４５６７８'):
                (profile / 'pairing.txt').write_text(invalid)
                with self.assertRaises(ValueError):
                    _pairing_token(host, profile)

    def test_address_profiles_do_not_mix_credentials(self):
        with tempfile.TemporaryDirectory() as temp, patch('phone_lan.CONFIG', Path(temp)):
            default = Path(temp)
            hotspot = default / '192.168.78.1'
            hotspot.mkdir()
            with redirect_stdout(io.StringIO()):
                prepare('192.168.3.109', token_only=True)
                prepare(hotspot.name, token_only=True)
            self.assertTrue((hotspot / 'pairing.txt').is_file())
            self.assertTrue((default / 'pairing.txt').is_file())
            self.assertEqual(LanServer('192.168.3.109', 8443, None, None, None).config, default)
            server = LanServer(hotspot.name, 8443, None, None, None)
            self.assertEqual(server.config, hotspot)
            explicit = LanServer(hotspot.name, 8443, None, None, None, config_dir=default)
            self.assertEqual(explicit.config, default)
            (hotspot / 'pairing.txt').unlink()
            with self.assertRaises(FileNotFoundError) as error:
                server.start()
            self.assertEqual(Path(error.exception.filename), hotspot / 'pairing.txt')

    def test_opt_in_binding(self):
        for host in ('0.0.0.0', '8.8.8.8', '169.254.4.5', '::', '', 'localhost', '172.32.0.1'):
            with self.assertRaises(ValueError):
                local_ip(host)
        for host in ('192.168.1.20', '10.0.0.1', '172.16.0.1', '127.0.0.1'):
            self.assertEqual(str(local_ip(host)), host)
        with self.assertRaises(ValueError):
            LanServer('192.168.1.2', 0, None, None, None)

    def test_token_only_and_private_files(self):
        with tempfile.TemporaryDirectory() as temp:
            cfg = Path(temp)
            out = io.StringIO()
            with redirect_stdout(out):
                prepare('127.0.0.1', cfg, token_only=True)
            token = cfg / 'pairing.txt'
            self.assertEqual(list(cfg.iterdir()), [token])
            self.assertNotIn(token.read_text().strip(), out.getvalue())
            self.assertEqual(token.stat().st_mode & 0o777, 0o600)
            with self.assertRaises(FileExistsError):
                prepare('127.0.0.1', cfg, token_only=True)
            token.chmod(0o644)
            with self.assertRaises(PermissionError):
                LanServer('127.0.0.1', 0, None, None, None, config_dir=cfg).start()


@unittest.skipUnless(importlib.util.find_spec('aiohttp') and importlib.util.find_spec('cryptography'),
                     'needs python3-aiohttp and python3-cryptography')
class Loopback(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        import aiohttp
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.cfg = Path(temp.name)
        with redirect_stdout(io.StringIO()):
            prepare('127.0.0.1', self.cfg)
        self.token = (self.cfg / 'pairing.txt').read_text().strip()
        self.root = self.cfg / 'phone'
        (self.root / 'viewer').mkdir(parents=True)
        for name in ASSETS:
            (self.root / name).write_text(name)
        # A stale installation can still contain the former 3D viewer.
        (self.root / 'viewer' / 'robot.js').write_text('private')
        (self.root / 'viewer' / 'meshes').mkdir()
        (self.root / 'viewer' / 'meshes' / 'base.STL').write_bytes(b'private')
        self.frames, self.closed = [], []
        self.state = {'vx': 1., 'vy': -.1, 'wz': 0., 'mode': 'MPC_TROT'}

        def accept(sid, data):
            if data[0] != 0xa1:
                raise ValueError('gate refused frame')
            self.frames.append((sid, data))

        self.server = LanServer('127.0.0.1', 0, accept, self.closed.append,
                                lambda: dict(self.state, q=[0] * 12), config_dir=self.cfg, root=self.root).start()
        self.addCleanup(self.server.stop)
        self.url = self.server.url
        tls = ssl.create_default_context(cadata=(self.cfg / 'dogpad-ca.cer').read_bytes())
        self.client = aiohttp.ClientSession(connector=aiohttp.TCPConnector(ssl=tls, limit_per_host=6))
        self.addAsyncCleanup(asyncio.sleep, .1)  # Let TLS close_notify drain before the loop exits.
        self.addAsyncCleanup(self.client.close)

    async def connect(self):
        ws = await self.client.ws_connect(self.url + '/pad', origin=self.url)
        await ws.send_json({'token': self.token})
        self.assertEqual(await ws.receive_json(timeout=2), {'ready': True})
        self.addAsyncCleanup(ws.close)
        return ws

    async def until(self, ws, key):
        for _ in range(6):
            msg = await ws.receive_json(timeout=1.)
            if key in msg:
                return msg[key]
        self.fail(f'Missing {key}')

    async def test_static_whitelist_host_and_origin(self):
        import aiohttp
        self.assertEqual(set(ASSETS), {'index.html', 'pad.css', 'pad.js', 'viewer/stand.png',
                                       'viewer/alerts.png'})
        for name in ('', *ASSETS):
            async with self.client.get(self.url + '/' + name) as response:
                self.assertEqual(await response.read(), (name or 'index.html').encode())
                csp = response.headers['Content-Security-Policy']
                self.assertIn("worker-src 'none'", csp)
                self.assertIn('connect-src wss://' + self.server.authority, csp)
                for forbidden in ('blob:', 'data:', 'unsafe-inline'):
                    self.assertNotIn(forbidden, csp)
        async with self.client.get(self.url + '/pad.js',
                                   headers={'Accept-Encoding': 'br,gzip'}) as response:
            self.assertEqual(response.headers['Content-Encoding'], 'gzip')
            self.assertEqual(await response.read(), b'pad.js')
        for path in ('/server.key', '/phone.address', '/viewer/source.js', '/?token=ignored'):
            async with self.client.get(self.url + path) as response:
                self.assertIn(response.status, (403, 404))
        async with self.client.get(self.url, headers={'Host': 'example.invalid'}) as response:
            self.assertEqual(response.status, 403)
        for origin in (None, 'https://example.invalid', self.url + '.invalid'):
            with self.assertRaises(aiohttp.WSServerHandshakeError):
                await self.client.ws_connect(self.url + '/pad', origin=origin)

    async def test_no_dynamic_model_routes(self):
        for name in ('robot.js', 'meshes/', 'meshes/base.STL', 'meshes/FL_thigh.STL', 'meshes/unknown.STL'):
            async with self.client.get(self.url + '/viewer/' + name) as response:
                self.assertEqual(response.status, 404)

    async def test_no_telemetry_before_auth_or_second_owner(self):
        ws = await self.client.ws_connect(self.url + '/pad', origin=self.url)
        await asyncio.sleep(.12)
        await ws.send_json({'token': 'wrong'})
        self.assertEqual((await ws.receive(timeout=1.)).data, 1008)
        self.assertFalse(self.frames or self.closed)
        active = await self.connect()
        other = await self.client.ws_connect(self.url + '/pad', origin=self.url)
        await other.send_json({'token': self.token})
        self.assertEqual((await other.receive(timeout=1.)).data, 1008)
        self.assertFalse(self.closed)
        self.assertEqual(await self.until(active, 'state'), self.state)

    async def test_frames_lite_and_rejection(self):
        ws = await self.connect()
        frame = bytes([0xA1, 73, 6, 226, 0, 0, 0])
        await ws.send_bytes(frame)
        self.assertEqual(await self.until(ws, 'ack'), 73)
        sid, seen = self.frames[0]
        self.assertTrue(sid.startswith('lan:'))
        self.assertEqual(seen, frame)
        self.assertEqual(await self.until(ws, 'state'), self.state)
        await ws.send_json({'lite': True})
        self.assertEqual(await self.until(ws, 'state'), self.state)
        await ws.send_json({'lite': False})
        self.assertEqual(await self.until(ws, 'state'), self.state)
        await ws.send_bytes(bytes(7))
        self.assertEqual((await ws.receive(timeout=1.)).data, 1008)
        self.assertEqual(self.closed, [sid])
        for data in (b'bad', bytes(400)):
            ws = await self.connect()
            await ws.send_bytes(data)
            self.assertIn((await ws.receive(timeout=1.)).data, (1008, 1009))
        self.assertEqual(len(self.frames), 1)

    async def test_optional_battery_with_no_joint_data(self):
        self.state['battery_pct'] = 76.5
        self.state['diag'] = dict(fault=2, fault_mask=64, fault_error=0,
                                  warning=6, motor_mask=4095, motor_error=5)
        ws = await self.connect()
        self.assertEqual(await self.until(ws, 'state'), self.state)
        self.state['battery_pct'] = None
        await ws.send_json({'lite': True})
        self.assertEqual(await self.until(ws, 'state'), self.state)

    async def test_backpressure_skips_old_telemetry_but_keeps_command_ack(self):
        # Leave actual WSS reads/writes in place. Only simulate the transport's
        # pending-byte counter, since loopback normally drains immediately.
        publish = self.server._publish
        pending = asyncio.Event()
        loop = asyncio.get_running_loop()
        transport = Mock()
        transport.is_closing.return_value = False

        def buffered():
            loop.call_soon_threadsafe(pending.set)
            return 4096

        transport.get_write_buffer_size.side_effect = buffered
        self.server._publish = lambda ws, _: publish(ws, transport)
        ws = await self.connect()
        await asyncio.wait_for(pending.wait(), timeout=1.)
        frame = bytes([0xa1, 23, 6, 40, 0, 0, 0])
        await ws.send_bytes(frame)
        self.assertEqual(await ws.receive_json(timeout=1.), {'ack': 23})
        self.assertEqual(self.frames[0][1], frame)
        self.state['vx'] = .2
        transport.get_write_buffer_size.side_effect = None
        transport.get_write_buffer_size.return_value = 0
        self.assertEqual(await ws.receive_json(timeout=1.), {'state': self.state})

    async def test_idle_releases_owner_and_stop_calls_close(self):
        ws = await self.connect()
        await ws.send_bytes(bytes([0xa1, 0, 0, 0, 0, 0, 0]))
        await self.until(ws, 'ack')
        await asyncio.sleep(.22)
        await ws.send_json({'lite': False})  # Does not count as a control heartbeat.
        await asyncio.sleep(.30)
        self.assertEqual(self.closed, [self.frames[0][0]])
        await ws.close()
        live = await self.connect()
        shutdown = asyncio.create_task(asyncio.to_thread(self.server.stop))
        self.assertEqual((await live.receive(timeout=2.)).data, 1001)
        await shutdown
        self.assertEqual(len(set(self.closed)), 2)


if __name__ == '__main__':
    unittest.main()
