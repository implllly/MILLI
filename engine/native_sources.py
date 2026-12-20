"""Source files, generators, exports and preprocessor definitions shared by all builds."""

from pathlib import Path


def targets(suffix):
    # source name, output path, exported symbols, preprocessor definitions
    specs = []

    def job(src, dst, names, *opts):
        specs.append((Path(src), Path(dst + suffix), names.split(), tuple(opts)))

    job('ethernet/scope.c', 'experiments/rj45/scope', 'sweep')
    job('usbbay/meter.c', 'experiments/usbbay/meter', 'stroke')
    job('usbbay/contact_log.c', 'experiments/usbbay/log', 'measure')
    job('usbbay/witness.c', 'experiments/usbbay/witness', 'witness')
    job('usbbay/witness.c', 'experiments/usbbay/formed', 'formed_witness', 'FORMED')
    job('throughhole/measure.c', 'experiments/tht/observer', 'trace')
    job('fastener/measure.cpp', 'experiments/fastener/measure', 'observe_key')
    job('precision/sensors.c', 'results/native/sensors', 'sensor_header sensor_version monitor')
    for site in ('flexlock', 'edgekey', 'railmount', 'springwire', 'spindlering'):
        probe = 'sense' if site in ('spindlering', 'springwire') else 'watch'
        job(f'{site}/{probe}.c', f'experiments/{site}/{probe}',
            'witness' if site == 'flexlock' else 'collect')
        job(f'{site}/monitor.c', f'experiments/{site}/monitor', 'tracked')
    job('curved.cpp', 'experiments/pistongland/curved', 'simulate')
    job('opticalseat/flexmeter.c', 'experiments/opticalseat/spring', 'padstep')
    for site, fn in [('wirepath', 'run_wire'), ('microstage', 'run_stage'), ('datumplate', 'run_gauge')]:
        job(f'{site}/monitor.cpp', f'experiments/{site}/monitor', fn)
    job('workpose/clearance.cpp', 'workpose/clearance', 'sweep')
    job('ports.c', 'openports/native/meter', 'witness')
    job('ports.c', 'openports/native/shell', 'formed_witness', 'FORMED')
    job('range.cpp', 'openports/native/range', 'sweep')
    job('readout.c', 'precisionheader/native/readout', 'trace')
    job('milli_living/mesh_audit.cpp', 'results/native/mesh_audit',
        'mesh_create mesh_free mesh_add mesh_check')
    job('pistongland/test_rod.cpp', 'experiments/pistongland/test_rod', 'predict')
    assert len(specs) == len({dst for _, dst, _, _ in specs}) == 30
    return specs


def generated(out):
    from openports.build import generated as usb
    from precisionheader.build import generated as header
    from pistongland.compile_curved import generated as curved

    _, _, _, meter, sweep = usb()
    _, readout = header()
    for name, text in [('ports.c', meter), ('range.cpp', sweep), ('readout.c', readout),
                       ('curved.cpp', curved())]:
        (out / name).write_text(text, encoding='utf-8', newline='\n')
