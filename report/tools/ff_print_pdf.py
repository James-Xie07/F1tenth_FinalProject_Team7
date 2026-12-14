#!/usr/bin/env python3
"""Print an HTML file to PDF with headless Firefox (WebDriver BiDi, standard library only).

    python3 ff_print_pdf.py in.html out.pdf [--port 9333]

Starts `firefox --headless --remote-debugging-port PORT` with a throw-away profile in the user's home (a snap Firefox
cannot read /tmp), opens the file, waits for it to load, and calls browsingContext.print (US Letter, no margins: the
page margins come from the document's own @page CSS, headers / footers off, backgrounds on).
"""
import argparse
import base64
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import time


class WS:
    """Minimal RFC 6455 client: text frames, client-side masking, no extensions."""

    def __init__(self, host, port, path):
        self.s = socket.create_connection((host, port), timeout=120)
        key = base64.b64encode(os.urandom(16)).decode()
        req = (f'GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
               f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n')
        self.s.sendall(req.encode())
        resp = b''
        while b'\r\n\r\n' not in resp:
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError('websocket handshake failed')
            resp += chunk
        head, self.buf = resp.split(b'\r\n\r\n', 1)
        if b' 101 ' not in head.split(b'\r\n')[0]:
            raise ConnectionError(head.decode(errors='replace'))

    def send(self, obj):
        data = json.dumps(obj).encode()
        hdr = bytearray([0x81])
        n = len(data)
        if n < 126:
            hdr.append(0x80 | n)
        elif n < 65536:
            hdr.append(0x80 | 126)
            hdr += struct.pack('>H', n)
        else:
            hdr.append(0x80 | 127)
            hdr += struct.pack('>Q', n)
        mask = os.urandom(4)
        hdr += mask
        self.s.sendall(bytes(hdr) + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def _read(self, n):
        while len(self.buf) < n:
            chunk = self.s.recv(1 << 20)
            if not chunk:
                raise ConnectionError('closed')
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def recv(self):
        payload = b''
        while True:
            b0, b1 = self._read(2)
            n = b1 & 0x7F
            if n == 126:
                n = struct.unpack('>H', self._read(2))[0]
            elif n == 127:
                n = struct.unpack('>Q', self._read(8))[0]
            payload += self._read(n)
            if b0 & 0x80:
                return json.loads(payload.decode())


class Bidi:
    def __init__(self, ws):
        self.ws, self.i = ws, 0

    def cmd(self, method, params):
        self.i += 1
        self.ws.send(dict(id=self.i, method=method, params=params))
        while True:
            msg = self.ws.recv()
            if msg.get('id') == self.i:
                if msg.get('type') == 'error':
                    raise RuntimeError(f"{method}: {msg.get('error')}: {msg.get('message')}")
                return msg['result']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('html')
    ap.add_argument('pdf')
    ap.add_argument('--port', type=int, default=9333)
    ap.add_argument('--wait', type=float, default=1.5, help='extra seconds after load (fonts, images)')
    a = ap.parse_args()
    html = os.path.abspath(a.html)
    profile = os.path.expanduser('~/ff_print_pdf_profile')
    shutil.rmtree(profile, ignore_errors=True)
    os.makedirs(profile)
    proc = subprocess.Popen(['firefox', '--headless', '--no-remote', '--profile', profile,
                             '--remote-debugging-port', str(a.port)],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        ws = None
        for _ in range(120):
            try:
                ws = WS('127.0.0.1', a.port, '/session')
                break
            except OSError:
                time.sleep(0.5)
        if ws is None:
            sys.exit('firefox remote agent did not come up')
        b = Bidi(ws)
        b.cmd('session.new', {'capabilities': {}})
        ctx = b.cmd('browsingContext.getTree', {})['contexts'][0]['context']
        b.cmd('browsingContext.navigate', {'context': ctx, 'url': 'file://' + html, 'wait': 'complete'})
        time.sleep(a.wait)
        res = b.cmd('browsingContext.print', {'context': ctx, 'background': True, 'shrinkToFit': False,
                                              'margin': {'top': 0, 'bottom': 0, 'left': 0, 'right': 0},
                                              'page': {'width': 21.59, 'height': 27.94}})
        with open(a.pdf, 'wb') as f:
            f.write(base64.b64decode(res['data']))
        try:
            b.cmd('session.end', {})
        except Exception:
            pass
    finally:
        try:
            os.killpg(proc.pid, 15)
        except ProcessLookupError:
            pass
        proc.wait(timeout=20)
        shutil.rmtree(profile, ignore_errors=True)
    print('wrote', a.pdf)


if __name__ == '__main__':
    main()
