"""Per-step independent contact accounting for an isolated pickup stroke."""

import numpy as np
import mujoco as mj
from itertools import combinations


class JawCheck:
    def __init__(self, e):
        self.v = e.a
        self.m = self.v.m
        self.d = self.v.d
        code = e.witness.code
        self.groups = {int(i): int(code[i]) - 71 for i in np.flatnonzero(np.isin(code, [71, 72]))}
        self.mould = self.m.geom('mould').id
        assert code[self.mould] == 80
        self.rows = []
        self.worst = 0.0
        self.nearest = np.inf
        self.close = 0
        self.seen = {}
        self.by_body = {}
        self.force = np.zeros(6)

    def record(self, idx, raw):
        contacts = [[], []]
        totals = np.zeros(2)
        contributions = {}
        for i, (g, h) in enumerate(self.d.contact.geom):
            if g != self.mould and h != self.mould:
                continue
            jaw = int(h if g == self.mould else g)
            if jaw not in self.groups:
                continue
            k = self.groups[jaw]
            point = self.d.contact[i]
            if point.efc_address < 0:
                continue
            mj.mj_contactForce(self.m, self.d, i, self.force)
            amount = float(self.force[0])
            totals[k] += amount
            if amount <= 1e-9:
                continue
            p = point.pos.copy() * 1e3
            contacts[k].append((jaw, p))
            self.rows.append([idx, i, jaw, k, *p, -1e6 * point.dist, amount])
            contributions[jaw] = contributions.get(jaw, 0.0) + amount
        for jaw, amount in contributions.items():
            self.seen[jaw] = max(self.seen.get(jaw, 0.0), amount)
        for cluster in contacts:
            for (a, p), (b, q) in combinations(cluster, 2):
                if a == b:
                    continue
                distance = float(np.linalg.norm(q - p) * 1e3)
                self.nearest = min(self.nearest, distance)
                if distance < 2.0:
                    self.close += 1
                    key = f'{min(a, b)}-{max(a, b)}'
                    self.by_body[key] = self.by_body.get(key, 0) + 1
        error = np.abs(totals - raw[9:11]).max()
        if error > 1e-9:
            raise ArithmeticError(('meter mismatch', idx, error))
        self.worst = max(self.worst, error)

    def report(self):
        return dict(
            max_meter_error_N=self.worst,
            loaded_samples=len(self.rows),
            cross_piece_pairs_within_2um=self.close,
            close_pairs=self.by_body,
            min_cross_piece_um=self.nearest if np.isfinite(self.nearest) else None,
            force_N_max_by_part={
                str(i) + ':' + self.v.names[i]: x for i, x in sorted(self.seen.items())
            },
            indices={str(i): [k, self.v.names[i]] for i, k in sorted(self.groups.items())},
            columns=[
                'step_index',
                'contact_index',
                'jaw_geom',
                'side_index',
                'x_mm',
                'y_mm',
                'z_mm',
                'penetration_um',
                'normal_N',
            ],
        )
