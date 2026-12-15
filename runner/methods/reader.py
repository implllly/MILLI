"""Cold check of the earlier, fixed RGB-only reading experiment.

This module estimates ID and spacing. It does not inspect any simulator state.
"""

from pathlib import Path
from itertools import product, permutations
import hashlib
import json
import csv
import sys

import cv2
import numpy as np
from PIL import Image
import id_reader

EXPECTED = '590435c62d968ece418ce21de48d6245d3633938c13bfac26cc48fef10b9cb36'
CAMERAS = ('left_wrist', 'head')
cv2.setNumThreads(1)
cv2.ocl.setUseOpenCL(False)


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def get(p):
    return json.loads(p.read_bytes())


def image(d, name):
    m = get(d / ('frame.json' if (d / 'frame.json').is_file() else 'read.json'))['images'][name]
    p = d / (name + '.png')
    assert sha(p) == m.get('sha256', m.get('checksum'))
    x = np.asarray(Image.open(p))
    assert (
        x.shape == (480, 640, 3)
        and x.dtype == np.uint8
        and m['raw'] == hashlib.sha256(x.tobytes()).hexdigest()
    )
    return x


def predict(calibration, frame, text, eye):
    if sha(Path(id_reader.__file__)) != EXPECTED:
        raise ValueError('reader version')
    return id_reader.select(calibration, dict(instruction=text, images={eye: frame}), eye)


def find_shift(a, b):
    """Fit a parabola to three neighboring normalized cross-correlations."""
    s = cv2.matchTemplate(b, a, cv2.TM_CCOEFF_NORMED)
    y, x = np.unravel_index(s.argmax(), s.shape)
    y = int(y)
    x = int(x)
    if 0 < y < len(s) - 1:
        p, q, r = map(float, s[y - 1 : y + 2, x])
        if 2 * q > p + r:
            y += 0.5 * (r - p) / (2 * q - p - r)
    return y - 0.5 * (len(s) - 1)


def pitch(calibration, frame):
    """Nominal rectification maps 40 mm to 160 px. Only the wrist is calibrated for this."""

    def to_plane(x):
        return id_reader.grey(id_reader.plane(x, 'left_wrist'))

    a, b = map(to_plane, (calibration, frame))
    # Regions outside the printed identification strip include the tray lips and slide edges.
    shifts = []
    for x, w, h in ((252, 100, 65), (333, 78, 58), (293, 102, 52), (235, 92, 56)):
        side = []
        for y in (136, 456):
            side.append(
                find_shift(
                    a[y - h : y + h, x - w : x + w], b[y - h - 16 : y + h + 16, x - w - 10 : x + w + 10]
                )
            )
        shifts.append((side[1] - side[0]) / 8)
    return float(np.clip(40 + np.median(shifts), 37.0, 43.0))


def check(source, orders, out):
    saved = list(csv.DictReader(orders.open(encoding='utf-8-sig')))
    idx = {(r['key'], r['marking'], r['reference'], r['camera'], r['mode']): r for r in saved}
    assert len(idx) == len(saved) == 1620
    rows = get(source / 'grid.json')['records']
    assert len(rows) == 55
    ink = ('color', 'gray', 'plain')
    images = {}
    info = []
    counts = {}
    for item in rows:
        key = item['key']
        d = source / key
        z = get(d / 'frame.json')
        assert z['item'] == item
        for kind in ink:
            folder = (source / kind if kind != 'color' else source) / key
            for eye in CAMERAS:
                a = image(folder, eye)
                if key == 'A00':
                    images[(kind, eye)] = a
                    continue
                for ref in dict.fromkeys(('color', kind)):
                    pred = predict(images[(ref, eye)], a, z['instruction'], eye)
                    assert pred['needle'] == item['asked']
                    j = item['serials'].index(pred['needle'])
                    for method, t in pred['result'].items():
                        r = idx.pop((key, kind, ref, eye, method))
                        assert t['choice'] == int(r['selected_slot0']) and j == int(r['target_slot0'])
                        assert (
                            str(t['choice'] == j) == r['correct']
                            and str(t['order'] == item['serials']) == r['all_correct']
                        )
                        assert abs(float(t['score']) - float(r['score'])) < 1e-6
                        g = (kind, ref, eye, method)
                        counts[g] = counts.get(g, 0) + int(t['choice'] == j)
            if kind == 'color':
                a = image(folder, 'left_wrist')
                pred = predict(images[('color', 'left_wrist')], a, z['instruction'], 'left_wrist')
                approx = 40 + (pred['local'][2][1] - pred['local'][0][1]) / 8.0
                info.append(
                    dict(
                        key=key,
                        layout=item['layout'],
                        seed=item['seed'],
                        readout=pitch(images[('color', 'left_wrist')], a),
                        label=approx,
                    )
                )
        if key in ('B18', 'B36', 'B54'):
            print('verified camera decisions through', key, flush=True)
    assert not idx
    for profile in ('serial', 'jitter', 'variable'):
        combos = {(tuple(q['serials']), q['asked']) for q in rows if q['layout'] == profile}
        assert combos == set(product(permutations((4, 5, 6)), (4, 5, 6)))
    out.mkdir(parents=True, exist_ok=False)
    with (out / 'spacing.csv').open('x', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(info[0]))
        w.writeheader()
        w.writerows(info)
    (out / 'verified.json').write_text(
        json.dumps(
            dict(
                grid=sha(source / 'grid.json'),
                orders=sha(orders),
                frozen_reader=EXPECTED,
                software=sha(Path(__file__)),
                cv=cv2.__version__,
                records=len(saved),
                images=len(rows) * 6,
                counts={'/'.join(k): v for k, v in counts.items()},
            ),
            indent=2,
        )
    )
    print('checked', len(rows) * 6, 'frames', len(saved), 'decisions', len(rows) - 1, 'orders')


if __name__ == '__main__':
    if not __debug__:
        raise ValueError('assertions required')
    check(*map(Path, sys.argv[1:]))
