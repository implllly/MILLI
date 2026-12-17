"""Optional AC-One USB observation profile. Only affects this Python process."""

from pathlib import Path
import hashlib
import sys

PROFILE = 'ac-usb-left-A252b-1'
RUNNER = 'ec44f67187610315fcc781e924a6b8806ebc5c7665e1bddd6d7fe6736258364d'
DATA = 'workbench/precisioncell/data/'
PINS = {
    'workcell.json': '66a3bdee43a6bea00d2e7b9bb9d897c8b6d6614ac0a0ea6286c504ef55efbc57',
    'usbbay/capture.py': '4cfc6e9127c6c2a9f8736b6c2bb094447ea5b699da8e8ff90a203bfce9387cfb',
    'usbbay/render.py': '13916271bb6b52da8ed84657cdc89fd8beef6d6ae20e95ca3d5de3da08588c30',
    'workbench/precisioncell/ray_site.py': '0c2eb284af26f83aa732ece14b921bc84956fbca9d964f4c1dda29bdedbbc33b',
    DATA + 'jaw_left.json': 'f021907c3e6ae54f7673f8634cfc215443c18e6d993883299f86a999032a5b9a',
    DATA + 'left_link7_finish.png': 'e09c10e26a764ce777478b870c0b7f18179dc3a6b83838d15019c06d314e9739',
    DATA + 'left_link8_finish.png': '5e863ffbbb5330f9a490790298469dbba73fbe4d88b69543befbe2db7d24e45c',
}


def check(path, expected):
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise ValueError('Version mismatch: ' + path.name)


def install():
    """Use the calibrated atlas on the AC-One left links for left-hand USB cases."""
    for path, expected in PINS.items():
        check(Path(path), expected)
    import usbbay.capture as capture

    check(Path(capture.__file__), PINS['usbbay/capture.py'])
    original = capture.eye
    if getattr(original, 'profile', None) == PROFILE:
        return

    def eye(x, w, spp, threads, opts=None):
        if x.c.hand != 'L':
            return original(x, w, spp, threads, opts)
        if x.c.item not in ('c', 'a'):
            raise ValueError('Unknown dual-arm USB setup')
        cfg = dict(opts or {})
        if cfg.get('left_finish', 'A252b') != 'A252b':
            raise ValueError('Conflicting jaw profile')
        cfg['left_finish'] = 'A252b'
        return original(x, w, spp, threads, cfg)

    eye.profile = PROFILE
    capture.eye = eye


def main(root):
    check(root / 'milli.py', RUNNER)
    sys.path.insert(0, str(root))
    import milli

    init = milli.init
    run = milli.run

    def start(path, original):
        wc = init(path, original)
        install()
        return wc

    def run_one(args):
        key = milli.key_for(args.key)
        row = milli.catalog()[1][key]
        if (
            row['arm'] != 'ac'
            or int(row['station']) not in (2, 3)
            or (row['control_hand'] if args.hand == 'auto' else args.hand) != 'left'
        ):
            raise ValueError('Requires a registered left-hand AC-One USB case')
        if args.observation not in ('rgb', 'rgb_proprio'):
            raise ValueError('A visual observation is required')
        return run(args)

    milli.init = start
    milli.run = run_one
    milli.VERSION += '+' + PROFILE
    from engine.visual_profile import stamp
    if stamp():
        milli.VERSION += '+' + stamp()
    milli.main()


if __name__ == '__main__':
    if len(sys.argv) < 3 or sys.argv[2] not in ('run', 'audit', 'record-info', '--help', '-h'):
        raise SystemExit('Usage: ac_usb.py runner run --help')
    main(Path(sys.argv.pop(1)).resolve())
