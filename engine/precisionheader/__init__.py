"""Populate the ICSP footprint on a Rev3e board from a separately rotated magazine."""


def make(
    arm,
    seed=0,
    placement=None,
    *,
    variant='nominal',
    hand='auto',
    precision='full',
    observation='rgb_proprio',
    command='joint',
    cameras=None,
    hz=20,
    horizon=160,
    **opts,
):
    from precisionbench import ProtocolSpec, make as create
    from precisionbench.fixtures import ICSP
    from workpose.design import valid_seed
    from .design import ARMS, Layout, sample
    from .bay import attached

    if arm not in ARMS:
        raise ValueError('unknown embodiment')
    from robot_views import check_hand
    check_hand(hand, arm)
    seed = valid_seed(seed)
    where = sample(seed) if placement is None else placement
    if not isinstance(where, Layout):
        raise TypeError('use a header Layout')
    if cameras is None:
        cameras = attached(where, arm) if observation in ('rgb', 'rgb_proprio') else ()
    opts.setdefault('render_threads', 2)
    spec = ProtocolSpec(
        start='feed',
        observation=observation,
        command=command,
        cameras=tuple(cameras),
        hz=hz,
        horizon=horizon,
        **opts,
    )
    return create(
        ICSP, spec, arm=arm, layout=where.code(arm, seed) + ('' if hand == 'auto' else '~' + hand), precision=precision, variant=variant
    )
