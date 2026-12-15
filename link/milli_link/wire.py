"""One bounded JSON header plus numeric C-order arrays. No pickle or executable payloads."""

import json
import math
import struct
import time
import numpy as np

VERSION = 1
MAX_HEADER = 128 * 1024
MAX_BYTES = 64 * 1024**2
ALLOWED = frozenset(
    np.dtype(k).str for k in ('?', 'b', 'B', 'h', 'H', 'i', 'I', 'q', 'Q', 'e', 'f', 'd')
)


def require(cond, what):
    if not cond:
        raise ValueError(what)


def encode(obj):
    return json.dumps(obj, allow_nan=False, ensure_ascii=False, separators=(',', ':')).encode()


def unique(items):
    d = dict(items)
    require(len(d) == len(items), 'duplicate JSON key')
    return d


def decode(data):
    value = json.loads(data, object_pairs_hook=unique)
    encode(value)  # Reject NaN, +/-Infinity, overflow, malformed Unicode.
    return value


def timeout(s, until):
    dt = None if until is None else until - time.monotonic()
    if dt is not None and dt <= 0:
        raise TimeoutError('MILLI model response deadline')
    s.settimeout(dt)


def read(s, n, until):
    buf = bytearray(n)
    view = memoryview(buf)
    while len(view):
        timeout(s, until)
        got = s.recv_into(view)
        if not got:
            raise EOFError('MILLI model link closed')
        view = view[got:]
    return buf


def describe(desc, limit):
    require(type(desc) is list and len(desc) <= 96, 'array count')
    specs = {}
    for name, code, shape in desc:
        require(type(name) is str and 0 < len(name) <= 128 and name not in specs, 'array key')
        require(type(code) is str and code in ALLOWED, 'numeric array dtype')
        require(
            type(shape) is list
            and 1 <= len(shape) <= 4
            and all(type(v) is int and 1 <= v <= 2**20 for v in shape),
            'array dimensions',
        )
        n = math.prod(shape) * np.dtype(code).itemsize
        limit -= n
        require(limit >= 0, 'array byte limit')
        specs[name] = (code, shape, n)
    return specs


def send(s, msg, arrays, until=None):
    raw = {k: np.ascontiguousarray(v) for k, v in arrays.items()}
    desc = [[k, v.dtype.str, list(v.shape)] for k, v in raw.items()]
    describe(desc, MAX_BYTES)
    header = encode([VERSION, msg, desc])
    require(len(header) <= MAX_HEADER, 'header length')
    timeout(s, until)
    s.sendall(struct.pack('!I', len(header)) + header)
    for v in raw.values():
        timeout(s, until)
        s.sendall(memoryview(v).cast('B'))


def receive(s, until=None, limit=MAX_BYTES):
    n = struct.unpack('!I', read(s, 4, until))[0]
    require(1 <= n <= MAX_HEADER, 'header length')
    version, msg, desc = decode(read(s, n, until))
    require(type(version) is int and version == VERSION and type(msg) is dict, 'version or header')
    arrays = {}
    for k, (code, shape, n) in describe(desc, limit).items():
        a = np.frombuffer(bytes(read(s, n, until)), dtype=code).reshape(shape)
        arrays[k] = a
    return msg, arrays
