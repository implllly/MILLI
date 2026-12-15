"""Same USB fixtures, native robot-specific hands. Call make once per seeded scene."""


def make(
    station,
    arm,
    seed=0,
    placement=None,
    *,
    profile='common',
    observation='rgb_proprio',
    command='joint',
    precision='full',
    cameras=None,
    hz=20,
    horizon=160,
    **options,
):
    from precisionbench import ProtocolSpec, make as registered
    from workpose.design import TASKS, valid_seed
    from .scene import tray, LINKS
    from .bay import encode

    seed = valid_seed(seed)
    if arm not in ('ac', *LINKS) or station not in ('usb_c', 'usb_a'):
        raise ValueError('unsupported USB embodiment or fixture')
    if placement is not None and profile != 'common':
        raise ValueError('choose a custom placement or a named preset')
    p = tray(station, seed, profile=profile) if placement is None else placement
    if arm == 'ac':
        from workpose import make as make_ac

        return make_ac(
            station,
            seed,
            p,
            precision=precision,
            observation=observation,
            command=command,
            cameras=cameras,
            hz=hz,
            horizon=horizon,
            **options,
        )
    code = encode(station, arm, seed, p)
    if cameras is None:
        cameras = ('head', LINKS[arm]) if observation in ('rgb', 'rgb_proprio') else ()
    protocol = ProtocolSpec(
        observation=observation,
        command=command,
        hz=hz,
        horizon=horizon,
        cameras=tuple(cameras),
        start='feed',
        **options,
    )
    return registered(TASKS[station], protocol, arm=arm, layout=code, precision=precision)
