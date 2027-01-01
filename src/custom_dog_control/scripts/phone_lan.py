"""Optional HTTPS/WSS transport for DogPad. No ROS imports or network on import."""
import asyncio
from contextlib import contextmanager
import gzip
import ipaddress
import json
import os
import re
import secrets
import socket
import ssl
import struct
import threading
import time
from pathlib import Path


CONFIG = Path.home() / '.config/custom_dog_control/phone-lan'
DOG_HOTSPOT = ('192.168.78.1', 8443)
WEB_LEASE = Path('/run/dogpad-web/lease.sock')
ASSETS = {
    'index.html': 'text/html',
    'pad.css': 'text/css',
    'pad.js': 'text/javascript',
    'viewer/stand.png': 'image/png',
    'viewer/alerts.png': 'image/png',
}


def local_ip(host):
    addr = ipaddress.IPv4Address(host)
    if str(addr) != host or not any(addr in ipaddress.IPv4Network(net) for net in
                                    ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16', '127.0.0.1/32')):
        raise ValueError('Use an explicit private IPv4 address or 127.0.0.1')
    return addr


def credentials_dir(address: ipaddress.IPv4Address):
    """Use one complete profile per bind address, with the original single-IP layout as default."""
    profile = CONFIG / str(address)
    return profile if profile.exists() or profile.is_symlink() else CONFIG


def _web_root():
    script = Path(__file__).resolve()
    source = script.parents[1] / 'phone'
    if source.is_dir():
        return source
    return script.parents[2] / 'share/custom_dog_control/phone'


def _secret(path):
    if path.stat().st_mode & 0o077:
        raise PermissionError(f'{path} must be private (chmod 600)')
    return path


def _pairing_token(host, config):
    token = _secret(config / 'pairing.txt').read_text().strip()
    # Only the dedicated Dog hotspot profile may opt in to an eight-digit PIN.
    if host == '192.168.78.1' and config == CONFIG / host and re.fullmatch(r'[0-9]{8}', token):
        return token
    if not re.fullmatch(r'[A-Za-z0-9_-]{22,64}', token):
        raise ValueError('Invalid pairing.txt, use setup_phone_lan.py')
    return token


@contextmanager
def _lan_socket(host, port, *, check_only=False):
    """Borrow the dedicated hotspot listener if present. Other profiles bind directly."""
    address = host, port
    if address != DOG_HOTSPOT or not WEB_LEASE.exists():
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(address)
            yield sock
        return

    # The standby web page has no control authority. A probe must never evict it.
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as lease:
        lease.settimeout(2.)
        lease.connect(str(WEB_LEASE))
        creds = struct.Struct('iII')
        _, uid, _ = creds.unpack(lease.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, creds.size))
        if uid != os.geteuid():
            raise PermissionError('Unexpected DogPad web service owner')
        lease.sendall(b'check' if check_only else b'take')
        if check_only:
            if lease.recv(16) != b'ok':
                raise OSError('DogPad web listener unavailable')
            yield None
            return

        reply, fds, flags, _ = socket.recv_fds(lease, 16, 1, socket.MSG_CMSG_CLOEXEC)
        try:
            if reply != b'ok' or len(fds) != 1 or flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                raise OSError('DogPad web listener unavailable')
            # Python 3.10 recv_fds may ignore the requested close-on-exec flag.
            os.set_inheritable(fds[0], False)
            listener = socket.socket(fileno=fds[0])
            fds.clear()
        finally:
            for fd in fds:
                os.close(fd)
        with listener:
            if (listener.family != socket.AF_INET or listener.type != socket.SOCK_STREAM
                    or listener.getsockname() != address
                    or not listener.getsockopt(socket.SOL_SOCKET, socket.SO_ACCEPTCONN)):
                raise OSError('Invalid DogPad web listener')
            yield listener


class LanServer:
    """One authenticated binary-command stream. Callbacks run on the LAN thread.

    on_frame(session_id, frame) must promptly pass a complete frame to the
    shared safety gate or raise an exception. on_close(session_id) releases
    that same session only. snapshot() returns a fresh, JSON-safe dict.
    """

    def __init__(self, host, port, on_frame, on_close, snapshot, *, root=None, config_dir=None):
        addr = local_ip(host)
        if not isinstance(port, int) or not (0 if addr.is_loopback else 1) <= port <= 65535:
            raise ValueError('Invalid phone LAN port')
        self.host, self.port = host, port
        self.on_frame, self.on_close, self.snapshot = on_frame, on_close, snapshot
        self.root = Path(root) if root is not None else _web_root()
        self.config = Path(config_dir) if config_dir is not None else credentials_dir(addr)
        self._thread = None
        self._ready = threading.Event()
        self._error = None
        self._active = None
        self._sockets = set()

    @property
    def authority(self):
        return self.host if self.port == 443 else f'{self.host}:{self.port}'

    @property
    def url(self):
        return 'https://' + self.authority

    def _load_profile(self):
        self._token = _pairing_token(self.host, self.config)
        self._retry_after = 0.
        self._tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        self._tls.minimum_version = ssl.TLSVersion.TLSv1_2
        self._tls.load_cert_chain(self.config / 'server.crt', _secret(self.config / 'server.key'))
        self._assets = {}
        for name, mime in ASSETS.items():
            path = self.root / name
            if name == 'viewer/stand.png' and not path.is_file():
                continue
            data = path.read_bytes()
            self._assets['/' + name] = (mime, data, gzip.compress(data, 3) if mime.startswith('text/') else None)

    def start(self):
        if self._thread:
            raise RuntimeError('LAN service already started')
        self._load_profile()
        self._thread = threading.Thread(target=self._worker, daemon=True, name='dogpad-https')
        self._thread.start()
        self._ready.wait()
        if self._error:
            raise self._error
        return self

    def stop(self):
        if self._thread and self._thread.is_alive():
            self._loop.call_soon_threadsafe(self._stop.set)
            self._thread.join()

    def _worker(self):
        try:
            asyncio.run(self._run())
        except Exception as error:
            self._error = error
        finally:
            self._ready.set()

    async def _run(self):
        from aiohttp import web
        self._loop = asyncio.get_running_loop()
        self._stop = asyncio.Event()
        app = web.Application(client_max_size=256)
        app.router.add_get('/{path:.*}', self._request)
        runner = web.AppRunner(app, access_log=None)
        with _lan_socket(self.host, self.port) as sock:
            await runner.setup()
            try:
                self.port = sock.getsockname()[1]
                await web.SockSite(runner, sock, ssl_context=self._tls).start()
                self._ready.set()
                await self._stop.wait()
                await asyncio.gather(*(ws.close(code=1001) for ws in list(self._sockets)),
                                     return_exceptions=True)
            finally:
                await runner.cleanup()

    async def _request(self, request):
        from aiohttp import web
        origins = request.headers.getall('Origin', [])
        if (not request.secure or request.headers.getall('Host', []) != [self.authority]
                or (origins and origins != [self.url]) or request.query_string):
            raise web.HTTPForbidden()
        if request.path == '/pad':
            if request.method != 'GET' or origins != [self.url] or len(self._sockets) >= 4:
                raise web.HTTPForbidden()
            return await self._pad(request)
        item = self._assets.get('/index.html' if request.path == '/' else request.path)
        if not item:
            raise web.HTTPNotFound()
        mime, data, compressed = item
        headers = {
            'Cache-Control': 'no-cache',
            'Referrer-Policy': 'no-referrer',
            'X-Content-Type-Options': 'nosniff',
            'X-Frame-Options': 'DENY',
            'Content-Security-Policy': "default-src 'none'; frame-ancestors 'none'; base-uri 'none'; "
                                       "script-src 'self'; style-src 'self'; img-src 'self'; "
                                       "worker-src 'none'; form-action 'none'; "
                                       f"connect-src wss://{self.authority}",
            'Vary': 'Accept-Encoding',
        }
        encodings = request.headers.get('Accept-Encoding', '').lower().split(',')
        if compressed and any(value.strip() == 'gzip' for value in encodings):
            data = compressed
            headers['Content-Encoding'] = 'gzip'
        return web.Response(body=data, content_type=mime, headers=headers)

    async def _pad(self, request):
        from aiohttp import web
        ws = web.WebSocketResponse(max_msg_size=256, compress=False, timeout=.4)
        await ws.prepare(request)
        self._sockets.add(ws)
        session = 'lan:' + secrets.token_hex(12)
        code = 1008
        tasks = []
        try:
            first = await asyncio.wait_for(ws.receive_json(), timeout=5.)
            if self._active or time.monotonic() < self._retry_after:
                return ws
            if (not isinstance(first, dict) or set(first) != {'token'} or
                    not isinstance(first['token'], str) or not first['token'].isascii() or
                    not secrets.compare_digest(first['token'], self._token)):
                if len(self._token) == 8:
                    self._retry_after = time.monotonic() + 1.
                return ws
            # No await between checking and taking ownership.
            self._active = session
            await ws.send_json({'ready': True})
            tasks = [asyncio.create_task(self._commands(ws, session)),
                     asyncio.create_task(self._publish(ws, request.transport))]
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
            code = 1000
        except (ValueError, TypeError, asyncio.TimeoutError, ConnectionError, RuntimeError):
            # Credentials and received content must not reach access logs.
            pass
        finally:
            for task in tasks:
                task.cancel()
            if self._active == session:
                self._active = None
                self.on_close(session)
            self._sockets.discard(ws)
            await asyncio.gather(*tasks, return_exceptions=True)
            await ws.close(code=code)
        return ws

    async def _commands(self, ws, session):
        from aiohttp import WSMsgType
        period_start = time.monotonic()
        deadline = period_start + 1.
        count = 0
        while not ws.closed:
            message = await asyncio.wait_for(ws.receive(), timeout=deadline - time.monotonic())
            now = time.monotonic()
            if now - period_start > 1.:
                period_start, count = now, 0
            count += 1
            if count > 80 or now >= deadline:
                raise ValueError('LAN frame rate or idle limit')
            if message.type == WSMsgType.TEXT:
                # Accept legacy display preferences without extending the heartbeat.
                setting = json.loads(message.data)
                if (not isinstance(setting, dict) or set(setting) != {'lite'} or
                        not isinstance(setting['lite'], bool)):
                    raise ValueError('Unsupported setting')
            elif message.type == WSMsgType.BINARY and len(message.data) == 7:
                # PhoneGate handles the stricter 180 ms deadman and arming.
                # Idle clients must also release the network session.
                deadline = now + .4
                self.on_frame(session, message.data)
                await ws.send_json({'ack': message.data[1]})
            elif ws.closed:
                break
            else:
                raise ValueError('Invalid phone command')

    async def _publish(self, ws, transport):
        while not ws.closed:
            await asyncio.sleep(1. / 12.)
            if ws.closed or transport is None or transport.is_closing():
                return
            # Commands and feedback share a single TLS stream. Never queue a
            # display update ahead of the next ACK if writes are backed up.
            # Sample again at the next tick instead of draining old telemetry.
            if transport.get_write_buffer_size():
                continue
            current = self.snapshot()
            data = {name: current[name] for name in ('vx', 'vy', 'wz', 'mode', 'battery_pct', 'diag')
                    if name in current}
            await ws.send_str(json.dumps({'state': data}, allow_nan=False, separators=(',', ':')))


if __name__ == '__main__':
    # Desktop preflight only. Do not start ROS, listen, or accept commands.
    import sys
    try:
        server = LanServer(sys.argv[1], int(sys.argv[2]), None, None, None)
        server._load_profile()
        with _lan_socket(server.host, server.port, check_only=True):
            pass
    except (OSError, ValueError, IndexError) as error:
        raise SystemExit(f'手机手柄启动检查失败，请检查热点、证书和端口占用。{error}')
