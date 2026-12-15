"""Trusted model-side bootstrap. Requires only NumPy and the model's own dependencies."""

import hashlib
import importlib.util
import os
from pathlib import Path
import socket
import sys

import numpy as np

# -I deliberately excludes this directory. Avoid importing the host package.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from wire import receive, require, send  # noqa: E402


def load(m):
    path = Path(m['script'])
    source = path.read_bytes()
    require(hashlib.sha256(source).hexdigest() == m['sha256'], 'model adapter changed')
    sys.path.insert(0, str(path.parent))
    spec = importlib.util.spec_from_file_location('_milli_user_policy', path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    exec(compile(source, str(path), 'exec'), vars(mod))
    candidate = mod.make(m['port'], m['settings'])
    router, skills = candidate if isinstance(candidate, tuple) else (candidate, {})
    require(isinstance(skills, dict) and None not in skills, 'skills mapping')
    require(
        all(callable(getattr(model, 'act', model)) for model in [router, *skills.values()]),
        'policy callable',
    )
    return {None: router, **skills}


def invoke_all(models, method):
    seen = set()
    for p in models.values():
        if id(p) not in seen:
            seen.add(id(p))
            if hasattr(p, method):
                getattr(p, method)()


def main(conn):
    models = {}
    request_id = 0
    try:
        while True:
            m, a = receive(conn)
            request_id += 1
            require(m['id'] == request_id, 'out of order')
            op = m['op']
            out = {'id': request_id, 'op': op}
            result = {}
            if op == 'open':
                require(request_id == 1, 'duplicate open')
                models = load(m)
                out.update(
                    skills=list(k for k in models if k is not None),
                    python=sys.version.split()[0],
                    numpy=np.__version__,
                    pid=os.getpid(), parent_pid=os.getppid(),
                )
            elif op == 'reset':
                invoke_all(models, 'reset')
            elif op == 'act':
                p = models[m['skill']]
                obs = dict(m['text'])
                for k, v in a.items():
                    if k.startswith('image/'):
                        obs.setdefault('images', {})[k[6:]] = v
                    else:
                        obs[k] = v
                u = getattr(p, 'act', p)(obs)
                if isinstance(u, dict):
                    out['route'] = u
                else:
                    v = np.asarray(u)
                    require(
                        v.ndim in (1, 2) and v.dtype.kind in 'fiu', 'numeric action vector or matrix'
                    )
                    result['actions'] = v.astype(np.float64, copy=False)
            elif op == 'close':
                break
            else:
                raise ValueError('unknown operation')
            send(conn, out, result)
    except (BrokenPipeError, EOFError, ConnectionResetError):
        pass
    except Exception as err:
        try:
            send(conn, {'id': request_id, 'error': type(err).__name__}, {})
        except OSError:
            pass
        raise
    finally:
        invoke_all(models, 'close')


if __name__ == '__main__':
    if sys.argv[1] == 'share' and os.name == 'nt':
        transport = socket.fromshare(sys.stdin.buffer.read(4096))
    else:
        transport = socket.socket(fileno=int(sys.argv[1]))
    with transport as link:
        link.set_inheritable(False)
        main(link)
