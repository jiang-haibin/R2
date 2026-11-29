# 本机 socketpair 的长度前缀协议；图像原始字节不经过 JSON 编码。
import json
import struct

PREFIX = struct.Struct('!II')
MAX_HEADER = 65536
MAX_PAYLOAD = 64 * 1024 * 1024


def _read_exact(sock, count):
    data = bytearray()
    while len(data) < count:
        chunk = sock.recv(count - len(data))
        if not chunk:
            raise EOFError('推理进程连接关闭')
        data.extend(chunk)
    return bytes(data)


def send_packet(sock, header, payload=b''):
    meta = json.dumps(header, ensure_ascii=False, allow_nan=False).encode('utf-8')
    if not 0 < len(meta) <= MAX_HEADER or len(payload) > MAX_PAYLOAD:
        raise ValueError('图像或消息长度超过接口上限')
    sock.sendall(PREFIX.pack(len(meta), len(payload)))
    sock.sendall(meta)
    if payload:
        sock.sendall(payload)


def receive_packet(sock):
    head_size, data_size = PREFIX.unpack(_read_exact(sock, PREFIX.size))
    if not 0 < head_size <= MAX_HEADER or data_size > MAX_PAYLOAD:
        raise ValueError('无效的推理消息长度')
    header = json.loads(_read_exact(sock, head_size).decode('utf-8'))
    if not isinstance(header, dict):
        raise ValueError('推理消息头必须为对象')
    return header, _read_exact(sock, data_size)
