"""Length-delimited NumPy records on a private child process's pipes."""
from contextlib import contextmanager
import io
import os
import struct
import subprocess
import sys

import numpy as np


def send(stream, **fields):
    buf = io.BytesIO()
    np.savez(buf, **fields)
    stream.write(struct.pack("!I", buf.tell()))
    stream.write(buf.getbuffer())
    stream.flush()


def receive(stream):
    head = stream.read(4)
    if not head:
        raise EOFError("Bridge worker closed its pipe. See worker stderr.")
    size, = struct.unpack("!I", head)
    if size > 32 * 1024**2:
        raise ValueError("Oversized bridge message")
    data = stream.read(size)
    if len(data) != size:
        raise EOFError("Incomplete bridge message")
    with np.load(io.BytesIO(data), allow_pickle=False) as archive:
        return dict(archive)


def output_pipe():
    # Redirect native library / Python messages away from the protocol.
    out = os.fdopen(os.dup(sys.stdout.fileno()), "wb")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    return out


@contextmanager
def worker(python, root, module, *args):
    env = dict(os.environ, PYTHONPATH=str(root), PYTHONNOUSERSITE="1")
    for key in ("PYTHONHOME", "VIRTUAL_ENV"):
        env.pop(key, None)
    with subprocess.Popen([python, "-m", module, *args], cwd=root, env=env,
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
        def request(**data):
            send(proc.stdin, **data)
            return receive(proc.stdout)
        try:
            yield request
        finally:
            proc.stdin.close()
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
