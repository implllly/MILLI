"""One public launch index for the original release and matched workcells.

A task identifier denotes the objective. Mechanism and layout revisions remain
explicit in the row. Use index() for all rows, schedule() for executable ones.
"""

from dataclasses import dataclass
from functools import lru_cache
from typing import Optional

from precisionbench.arena import schedule as original
from precisionbench.catalog import SITES

VERSION = 'workcell-2.0'
ARMS = ('ac', 'l5', 'piper', 'panda')
PORTS = {'usb_c': 2, 'usb_a': 3}

# Generated from the complete two-architecture reach and visibility audit,
# before running an assembly policy. Every unavailable entry stays in index().
EXCLUSIONS = {
    ('transfer', 'ac', 0): 'view',
    ('transfer', 'panda', 1): 'view',
    ('transfer', 'panda', 5): 'view',
    ('extended', 'ac', 0): 'view',
    **{('extended', 'ac', seed): 'ik' for seed in (1, 2, 3, 4, 6)},
    **{('extended', 'panda', seed): 'view' for seed in (1, 3, 5, 7)},
    ('extended', 'l5', 1): 'view',
}


@dataclass(frozen=True)
class Trial:
    key: str
    track: str
    station: int
    task: str
    arm: str
    seed: int
    start: str
    split: str
    profile: str
    variant: str
    paired: str = ''
    exclusion: str = ''
    baseline: Optional[str] = None

    @property
    def usable(self):
        return not self.exclusion

    @property
    def physical_group(self):
        # Include the fixture but deliberately exclude arm and material stress.
        # Variants of the same draw are one cluster, never independent observations.
        return self.track, self.station, self.profile, self.seed

    @property
    def title(self):
        return SITES[self.station - 1].title

    @property
    def role(self):
        if self.exclusion:
            return 'unavailable'
        if self.track == 'base':
            return 'original'
        if self.split in ('fault', 'tolerance'):
            return self.split
        return 'specific' if self.split == 'specific' else 'matched'

    def open(
        self,
        observation='rgb_proprio',
        command='joint',
        *,
        hz=20,
        horizon=160,
        width=320,
        samples=4,
        stride=1,
        maximum_chunk=12,
        language='zh',
        render_threads=2,
        hand='auto',
        legacy=False,
    ):
        """Open a fresh environment. The caller submits every action after reset."""
        if not self.usable:
            raise ValueError('unavailable layout: ' + self.exclusion)
        if _keys().get(self.key) != self:
            raise ValueError('unregistered case')
        from robot_views import check_hand
        from .episode import FixedEpisode

        check_hand(hand, self.arm)
        if legacy and hand != 'auto':
            raise ValueError('legacy replay uses its original action channels')
        native = self._native(observation, command, hz, horizon, width, samples, stride,
                              maximum_chunk, language, render_threads, hand, legacy)
        try:
            return FixedEpisode(native, self, hand, legacy)
        except Exception:
            native.close()
            raise

    def _native(self, observation, command, hz, horizon, width, samples, stride,
                maximum_chunk, language, render_threads, hand, legacy):
        opts = dict(
            hz=hz,
            horizon=horizon,
            width=width,
            samples=samples,
            stride=stride,
            maximum_chunk=maximum_chunk,
            language=language,
            render_threads=render_threads,
        )
        if self.track == 'base':
            return _original()[self.baseline].open(
                observation, command, hand=hand, legacy=legacy, **opts
            )
        import toolspace

        if self.track == 'usb':
            if hand != 'auto':
                opts['side'] = hand[0].upper()
            return toolspace.make(
                'usb_c' if self.station == 2 else 'usb_a',
                self.arm,
                self.seed,
                profile=self.profile,
                observation=observation,
                command=command,
                **opts,
            )
        if self.track == 'icsp':
            from precisionheader.design import sample
            if hand != 'auto':
                opts['hand'] = hand

            return toolspace.make(
                'icsp',
                self.arm,
                self.seed,
                sample(self.seed, profile=self.profile),
                variant=self.variant,
                observation=observation,
                command=command,
                **opts,
            )
        raise ValueError('unknown track')

    def run(self, policy, *, save=None, skills=None, **options):
        """One closed-loop episode. Only public observations are routed to policy."""
        from precisionbench import Harness

        with Harness(self.open(**options), policy, skills=skills) as job:
            return job.run(self.seed, save=save)


@lru_cache(maxsize=1)
def _original():
    return original()


def _make():
    for k, row in _original().items():
        yield Trial(
            'base/' + k,
            'base',
            row.station,
            row.task,
            row.arm,
            row.seed,
            row.start,
            row.split,
            row.layout,
            row.variant,
            'base/' + row.paired if row.paired else '',
            baseline=k,
        )
    for label, station in PORTS.items():
        task = SITES[station - 1].primary
        for profile, length in [('common', 12), ('offset', 6)]:
            for seed in range(length):
                for arm in ARMS:
                    key = f'{label}/{profile}/{seed:02}/{arm}'
                    yield Trial(
                        key, 'usb', station, task, arm, seed, 'feed', 'matched', profile, 'nominal'
                    )
    task = SITES[4].primary
    for profile in ('centre', 'transfer', 'extended'):
        for seed in range(8):
            matched = all((profile, b, seed) not in EXCLUSIONS for b in ARMS)
            for arm in ARMS:
                key = f'icsp/{profile}/{seed:02}/{arm}'
                reason = EXCLUSIONS.get((profile, arm, seed), '')
                split = 'unavailable' if reason else 'matched' if matched else 'specific'
                yield Trial(
                    key, 'icsp', 5, task, arm, seed, 'feed', split, profile, 'nominal', exclusion=reason
                )
                if profile == 'centre' and seed == 1:
                    for variant in ('limit', 'tight', 'roomy', 'missing', 'bent'):
                        group = 'fault' if variant in ('missing', 'bent') else 'tolerance'
                        yield Trial(
                            key + '/' + variant,
                            'icsp',
                            5,
                            task,
                            arm,
                            seed,
                            'feed',
                            group,
                            profile,
                            variant,
                            key,
                        )


@lru_cache(maxsize=1)
def _keys():
    rows = tuple(_make())
    cases = {r.key: r for r in rows}
    if len(cases) != len(rows) or len(cases) != 948:
        raise RuntimeError('launch index size mismatch')
    distinct = {(r.task, r.arm) for r in rows if r.usable}
    if len(distinct) != 45 or len({t for t, a in distinct}) != 33 or sum(r.usable for r in rows) != 934:
        raise RuntimeError('incorrect task coverage')
    groups = {}
    for r in rows:
        if r.role == 'matched':
            groups.setdefault(r.physical_group, []).append(r.arm)
        if r.paired:
            parent = cases[r.paired]
            if (r.arm, r.seed, r.task) != (parent.arm, parent.seed, parent.task):
                raise RuntimeError('unpaired stress draw')
        if r.start != 'feed' and r.track != 'base':
            raise RuntimeError('hidden prefix')
    if len(groups) != 49 or any(sorted(x) != sorted(ARMS) for x in groups.values()):
        raise RuntimeError('a matched layout is incomplete')
    return cases


def index():
    """All planned rows, with reason codes for the documented exclusions."""
    return _keys().copy()


def schedule(*, track=None, station=None, task=None, arm=None, split=None, role=None):
    """Return an ordered dict of valid rows. Filter by one or more named fields."""
    where = dict(track=track, station=station, task=task, arm=arm, split=split, role=role)
    selected = {
        k: r
        for k, r in _keys().items()
        if r.usable and all(v is None or getattr(r, f) == v for f, v in where.items())
    }
    if not selected:
        raise ValueError('no registered cases match the request')
    return selected
