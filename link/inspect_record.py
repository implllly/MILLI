"""Read a recorded interface. Never load model code, copy targets, render or step."""

import argparse
from pathlib import Path
import json
import h5py

from milli_link.contract import match, signature
from milli_link.wire import decode, require


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('record', type=Path, help='observations.h5')
    parser.add_argument('--check', type=Path, help='compare with an existing adapter config')
    args = parser.parse_args()
    with h5py.File(args.record, 'r') as f:
        p = decode(f['meta/interface'].asstr()[()])
        if p['arm'] == 'ac' and 'control_hand' not in p:
            # Historical RGB-only logs have no authoritative actuator labels.
            joints = (p['calibration'] or {}).get('joints', [])
            starts = tuple(joints[::8])
            p['control_hand'] = {('left_j1',): 'left', ('right_j1',): 'right',
                                 ('left_j1', 'right_j1'): 'both'}.get(starts, 'unknown')
            if args.check:
                require(p['control_hand'] != 'unknown', 'legacy record lacks joint labels')
        result = {'match': signature(p), 'chunk': p['chunk'], 'horizon': p['horizon']}
        if p['calibration']:
            c = p['calibration']
            result.update(joints=c['joints'], units=c['units'], wrist=c['wrist'])
        if p['cameras']:
            shapes = {k: f['data/images'][k].shape[1:] for k in p['cameras']}
            widths = {s[1] for s in shapes.values()}
            require(len(widths) == 1, 'unequal stored widths')
            result.update(width=widths.pop(), shapes=shapes)
    if args.check:
        cfg = decode(args.check.read_bytes())
        match(p, cfg)
        require(cfg.get('width') == result.get('width'), 'wrong recorded width')
        result['config_agrees_with_record'] = True
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
