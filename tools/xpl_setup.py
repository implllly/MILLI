"""Register a sibling MILLI checkout with the XPolicyLab simulation launcher."""
import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
HOOK = r'''# MILLI XPolicyLab client
_milli_dispatch() {
    local bench="" arg
    for arg in "$@"; do
        if [[ "$arg" == --bench_name=MILLI ]]; then
            bench=MILLI
        elif [[ "$bench" == --bench_name ]]; then
            bench="$arg"
        elif [[ "$arg" == --bench_name ]]; then
            bench="$arg"
        fi
    done
    if [[ "$bench" == MILLI ]]; then
        exec bash "$(dirname "${BASH_SOURCE[0]}")/../MILLI/examples/xpolicylab/eval_policy.sh" "$@"
    fi
}
_milli_dispatch "$@"
unset -f _milli_dispatch
'''
FALLBACK = '''echo "No installed simulator for the requested benchmark" >&2
exit 2
'''


@dataclass
class Change:
    path: Path
    before: bytes | None
    after: bytes
    mode: int

    def write(self, data):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if data is None:
            self.path.unlink()
            return
        with tempfile.NamedTemporaryFile(dir=self.path.parent, delete=False) as out:
            temp = Path(out.name)
            try:
                out.write(data)
                out.flush()
                temp.chmod(self.mode)
                os.replace(temp, self.path)
            finally:
                temp.unlink(missing_ok=True)


def changes(root, chain=False):
    home = root.parent
    xpl = home / "XPolicyLab"
    source = root / "examples/xpolicylab"
    if root.name != "MILLI" or not (xpl / "utils/setup_env_client.sh").is_file():
        raise ValueError("expected sibling checkouts named MILLI and XPolicyLab")
    pending = []

    def stage(path, desired, executable=False):
        old = path.read_bytes() if path.exists() else None
        if old == desired:
            return
        if path.is_symlink() or not path.resolve().is_relative_to(home):
            raise ValueError(f"refusing to replace linked or external file: {path}")
        mode = stat.S_IMODE(path.stat().st_mode) if old is not None else (0o755 if executable else 0o644)
        pending.append(Change(path, old, desired, mode))

    for example in sorted((source / "env_cfg").rglob("*.yml")):
        path = home / example.relative_to(source)
        if path.exists() and example.read_bytes() != path.read_bytes():
            raise ValueError(f"conflicting environment file: {path}")
        stage(path, example.read_bytes())

    robots = json.loads((source / "env_cfg/robot/_robot_info.json").read_bytes())
    for base in (home / "env_cfg", xpl / "utils"):
        path = base / "robot/_robot_info.json"
        if base == xpl / "utils" and not path.is_file():
            raise ValueError(f"incomplete XPolicyLab checkout: {path}")
        text = path.read_text() if path.exists() else "{}\n"
        old = json.loads(text)
        if not isinstance(old, dict):
            raise ValueError(f"expected object in {path}")
        for key in robots.keys() & old.keys():
            if old[key] != robots[key]:
                raise ValueError(f"conflicting robot {key} in {path}")
        missing = {k: v for k, v in robots.items() if k not in old}
        if missing:
            block = ",\n".join(f'    "{k}": {json.dumps(v)}' for k, v in missing.items())
            begin = text.index("{") + 1
            new = text[:begin] + "\n" + block + ("," if old else "\n") + text[begin:]
            if json.loads(new) != {**old, **robots}:
                raise ValueError(f"unable to merge {path}")
            stage(path, new.encode())

    # MILLI exports the same xspark v1.0 container. No changes to decoding.
    loader = xpl / "utils/data_loader.py"
    text = loader.read_text()
    old = 'if data_type in {"xspark", "RoboDojo"}:'
    new = 'if data_type in {"xspark", "RoboDojo", "MILLI"}:'
    if new not in text:
        if text.count(old) != 1:
            raise ValueError("unrecognized XPolicyLab data loader, check the documented upstream revision")
        stage(loader, text.replace(old, new).encode())

    entry = home / "scripts/eval_policy.sh"
    if entry.is_symlink() and entry.resolve() == (source / "eval_policy.sh").resolve():
        return pending
    if not entry.exists():
        stage(entry, ("#!/usr/bin/env bash\n" + HOOK + FALLBACK).encode(), True)
    else:
        body = entry.read_text()
        if HOOK not in body:
            if not chain:
                raise ValueError(f"{entry} already exists. Review it, then use setup --chain for a Bash script")
            first, sep, rest = body.partition("\n")
            if not sep or not first.startswith("#!") or not first.endswith("bash") or "_milli_dispatch" in body:
                raise ValueError(f"cannot extend this script safely: {entry}")
            stage(entry, (first + sep + HOOK + rest).encode())
    return pending


def apply(pending):
    completed = []
    try:
        for change in pending:
            current = change.path.read_bytes() if change.path.exists() else None
            if current != change.before or change.path.is_symlink():
                raise ValueError(f"file changed while installing: {change.path}")
            change.write(change.after)
            completed.append(change)
    except BaseException:
        for change in reversed(completed):
            if change.path.read_bytes() == change.after:
                change.write(change.before)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="verify registration and client imports")
    mode.add_argument("--dry-run", action="store_true", help="list changes without installing")
    parser.add_argument("--chain", action="store_true", help="extend an existing Bash eval_policy.sh")
    parser.add_argument("--no-deps", action="store_true", help="use already installed XPolicyLab dependencies")
    args = parser.parse_args()
    pending = changes(ROOT, args.chain)
    for change in pending:
        print("Register:", change.path.relative_to(ROOT.parent))
    if args.dry_run:
        return
    if args.check and pending:
        raise ValueError("registration incomplete. Run bash milli xpl setup")
    if not args.check and not args.no_deps:
        command = (["uv", "pip", "install", "--python", sys.executable] if shutil.which("uv") else
                   [sys.executable, "-m", "pip", "install"])
        subprocess.run([*command, "-c", ROOT / "requirements.txt", ROOT.parent / "XPolicyLab"], check=True)
    sys.path.insert(0, str(ROOT.parent))
    from client_server.ws.model_client import WsModelClient
    from XPolicyLab.utils.process_data import get_action_dim, get_batch_size
    if not callable(WsModelClient):
        raise ValueError("install the upstream XPolicyLab client")
    if not args.check:
        apply(pending)
    xpl = ROOT.parent / "XPolicyLab"
    for config in ("milli_single6", "milli_single7", "milli_dual6", "milli_dual7"):
        for mode in ("joint", "ee"):
            width = subprocess.check_output(["bash", xpl / "utils/get_action_dim.sh",
                                             ROOT.parent, config, mode], text=True)
            if get_action_dim(config, mode) != int(width) or get_batch_size(config) != 1:
                raise ValueError(f"runtime and training registration disagree for {config}/{mode}")
    print("MILLI registered. Verified four robot configurations for joint and ee control.")


if __name__ == "__main__":
    try:
        main()
    except (ImportError, ValueError, OSError, subprocess.CalledProcessError) as exc:
        sys.exit(f"milli xpl setup: {exc}")
