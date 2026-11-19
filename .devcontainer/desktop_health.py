"""Check the VNC backend and a complete RFB handshake through the noVNC proxy."""
import argparse
import base64
import hashlib
import http.client
import os
import socket
import struct
import sys


class WebSocket:
    """Small binary WebSocket stream for the local websockify health check."""
    def __init__(self, sock):
        self.sock = sock
        self.file = sock.makefile('rb')
        self.pending = bytearray()
        key = base64.b64encode(os.urandom(16)).decode()
        sock.sendall((
            'GET /websockify HTTP/1.1\r\nHost: localhost:6080\r\n'
            'Upgrade: websocket\r\nConnection: Upgrade\r\n'
            f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n'
            'Sec-WebSocket-Protocol: binary\r\n\r\n').encode())
        status = self.file.readline(4096)
        if not status.startswith(b'HTTP/1.1 101 '):
            raise ValueError('web proxy did not upgrade to WebSocket')
        headers = {}
        for _ in range(32):
            line = self.file.readline(4096)
            if line == b'\r\n':
                break
            name, value = line.decode().split(':', 1)
            headers[name.lower()] = value.strip()
        else:
            raise ValueError('invalid WebSocket response headers')
        accept = base64.b64encode(hashlib.sha1(
            (key+'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest()).decode()
        if headers.get('sec-websocket-accept') != accept:
            raise ValueError('invalid WebSocket upgrade acceptance')

    def raw(self, count):
        data = self.file.read(count)
        if len(data) != count:
            raise ValueError('connection closed before VNC handshake completed')
        return data

    def send(self, data, opcode=2):
        if len(data) > 125:
            raise ValueError('health-check writes must fit a short WebSocket frame')
        mask = os.urandom(4)
        masked = bytes(value ^ mask[i % 4] for i, value in enumerate(data))
        self.sock.sendall(bytes((0x80 | opcode, 0x80 | len(data)))+mask+masked)

    def read(self, count):
        while len(self.pending) < count:
            first, second = self.raw(2)
            opcode = first & 0x0f
            size = second & 0x7f
            if size == 126:
                size, = struct.unpack('!H', self.raw(2))
            elif size == 127:
                size, = struct.unpack('!Q', self.raw(8))
            if size > 65536 or second & 0x80:
                raise ValueError('invalid server WebSocket frame')
            data = self.raw(size)
            if opcode in (0, 2):
                self.pending.extend(data)
            elif opcode == 9:
                self.send(data, opcode=10)
            elif opcode != 10:
                raise ValueError('web proxy closed or sent non-binary VNC data')
        data = bytes(self.pending[:count])
        del self.pending[:count]
        return data

    def close(self):
        try:
            self.send(struct.pack('!H', 1000), opcode=8)  # normal WebSocket closure
        except OSError:
            pass
        finally:
            self.file.close()


def rfb_handshake(stream):
    if stream.read(12) != b'RFB 003.008\n':
        raise ValueError('VNC backend did not send the expected RFB greeting')
    stream.send(b'RFB 003.008\n')
    count, = stream.read(1)
    if not count or 1 not in stream.read(count):
        raise ValueError('VNC backend does not offer the configured no-password mode')
    stream.send(b'\x01')
    if stream.read(4) != b'\0\0\0\0':
        raise ValueError('VNC backend rejected the handshake')
    stream.send(b'\x01')  # shared session; never disconnect another browser
    width, height, _, name_size = struct.unpack('!HH16sI', stream.read(24))
    if not (0 < width <= 16384 and 0 < height <= 16384) or name_size > 4096:
        raise ValueError('VNC backend returned invalid framebuffer information')
    stream.read(name_size)
    return width, height


def check():
    page = http.client.HTTPConnection('127.0.0.1', 6080, timeout=.7)
    try:
        page.request('GET', '/vnc.html')
        response = page.getresponse()
        if response.status != 200:
            raise ValueError('noVNC page is unavailable')
        response.read()
    finally:
        page.close()
    with socket.create_connection(('127.0.0.1', 5900), timeout=.7) as backend:
        with backend.makefile('rb') as greeting:
            if greeting.read(12) != b'RFB 003.008\n':
                raise ValueError('port 5900 is not a ready VNC backend')
    with socket.create_connection(('127.0.0.1', 6080), timeout=.7) as proxy:
        stream = None
        try:
            stream = WebSocket(proxy)
            return rfb_handshake(stream)
        finally:
            if stream is not None:
                stream.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--quiet', action='store_true')
    args = parser.parse_args()
    try:
        width, height = check()
    except (OSError, ValueError, http.client.HTTPException) as exc:
        if not args.quiet:
            print('Desktop is not ready: '+str(exc), file=sys.stderr)
        return 1
    if not args.quiet:
        print(f'Desktop ready: VNC backend + WebSocket proxy, framebuffer {width}x{height}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
