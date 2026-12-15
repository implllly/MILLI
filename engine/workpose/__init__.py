"""PrecisionBench placement extension. Run make once per seeded tray."""

__all__ = ['Placement', 'Choice', 'Unavailable', 'select', 'sample', 'make', 'open_choice']


def __getattr__(name):
    if name in ('Placement', 'Choice', 'Unavailable', 'select', 'sample'):
        # Importing the install entry point must not load the simulator.
        from importlib import import_module

        mod = import_module('.planning', __package__)
        globals().update(
            {k: getattr(mod, k) for k in ('Placement', 'Choice', 'Unavailable', 'select', 'sample')}
        )
        return globals()[name]
    raise AttributeError(name)


def open_choice(
    choice,
    *,
    precision='full',
    observation='rgb_proprio',
    command='joint',
    hz=20,
    horizon=140,
    cameras=None,
    **protocol,
):
    """Construct a normal gym environment with a stable sensor contract for this placement."""
    from precisionbench import ProtocolSpec
    from precisionbench import make as create

    from .design import TASKS

    if precision not in ('full', 'convergence'):
        raise ValueError('use full mechanics for placement experiments')
    if cameras is None:
        cameras = choice.cameras if observation in ('rgb', 'rgb_proprio') else ()
    p = ProtocolSpec(
        observation=observation,
        command=command,
        start='feed',
        cameras=tuple(cameras),
        hz=hz,
        horizon=horizon,
        **protocol,
    ).validate()
    return create(TASKS[choice.mount.station], p, arm='ac', precision=precision, layout=choice.layout)


def make(station, seed=0, placement=None, *, side=None, tail=None, pitch=None, **options):
    """A fresh placement is selected by make. The returned env.reset repeats its exact layout."""
    from .planning import select as decide

    return open_choice(decide(station, seed, placement, side=side, tail=tail, pitch=pitch), **options)
