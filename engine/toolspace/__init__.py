"""Robot geometry shared by PrecisionBench workcell extensions."""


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
    **opts,
):
    opts.setdefault('render_threads', 2)
    if station == 'icsp':
        from precisionheader import make as header

        if profile != 'common':
            raise ValueError('use a header layout')
        return header(
            arm,
            seed,
            placement,
            observation=observation,
            command=command,
            precision=precision,
            cameras=cameras,
            hz=hz,
            horizon=horizon,
            **opts,
        )
    if arm == 'ac':
        from openports import make as stock

        return stock(
            station,
            arm,
            seed,
            placement,
            profile=profile,
            observation=observation,
            command=command,
            precision=precision,
            cameras=cameras,
            hz=hz,
            horizon=horizon,
            **opts,
        )
    from precisionbench import ProtocolSpec, make as create
    from openports.scene import tray, LINKS
    from openports.bay import encode
    from workpose.design import TASKS, valid_seed

    seed = valid_seed(seed)
    if arm not in LINKS or station not in ('usb_c', 'usb_a'):
        raise ValueError('unsupported USB embodiment or fixture')

    if placement is not None and profile != 'common':
        raise ValueError('explicit layout or preset')
    p = tray(station, seed, profile=profile) if placement is None else placement
    code = 'opm1~' + encode(station, arm, seed, p)[5:]
    if cameras is None:
        cameras = ('head', LINKS[arm]) if observation in ('rgb_proprio', 'rgb') else ()
    spec = ProtocolSpec(
        start='feed',
        observation=observation,
        command=command,
        cameras=tuple(cameras),
        hz=hz,
        horizon=horizon,
        **opts,
    )
    return create(TASKS[station], spec, arm=arm, layout=code, precision=precision)
