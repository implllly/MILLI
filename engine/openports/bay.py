"""Shared USB protocol for the three open manipulators. Commands enter only via Assembly.step."""

import numpy as np
from gymnasium import spaces

from precisionbench.assembly import Assembly
from precisionbench.fixtures import instruction
from precisionbench.ethernet import free
from usbbay.qualify import grade
from workpose.design import TASKS, Placement, valid_seed, fixed
from .scene import Single, config, ARMS, USBS
from .reach import choose
from .sensors import built_in, contract
from .optical import Optics
from .audit import Meter
from .servo import Servo

PREFIX = 'opc1~'


def encode(station, arm, seed, p):
    if arm not in ARMS or station not in USBS:
        raise ValueError('unrecognized workcell')
    coords = [p.x, p.y, p.yaw, p.feed_dx, p.feed_dy, p.backoff]
    return PREFIX + '~'.join(map(str, [station, arm, valid_seed(seed), *map(fixed, coords)]))


def decode(code, task, arm):
    if not isinstance(code, str) or not code.startswith(PREFIX) or len(code) > 128:
        raise ValueError('open USB placement required')
    station, machine, seed, *coords = code[len(PREFIX) :].split('~')
    if arm != machine or station not in USBS or task != TASKS[station] or len(coords) != 6:
        raise ValueError('configuration does not match deployment')
    seed = valid_seed(int(seed))
    p = Placement(*(int(i) / 1000.0 for i in coords))
    if encode(station, arm, seed, p) != code:
        raise ValueError('noncanonical deployment')
    return station, seed, p


class Port(Assembly):
    def __init__(self, protocol, *, task, arm, precision='full', layout, variant='nominal'):
        self.protocol = p = protocol.validate()
        refined = layout.startswith('opm1~')
        key = 'opc1~' + layout[5:] if refined else layout
        station, self.bound_seed, placement = decode(key, task, arm)
        factory, planner = Single, choose
        if refined:
            from toolspace.contact import Detailed
            from toolspace.proposal import select
            factory, planner = Detailed, select
        if variant != 'nominal' or p.start != 'feed' or p.command == 'policy_local':
            raise ValueError('real feed start, nominal hardware, public commands required')
        if p.hz > 200 or p.horizon / p.hz > 15.0:
            raise ValueError('maximum control rate 200 Hz and horizon 15 s')
        if p.reward == 'privileged_dense' and p.observation != 'state':
            raise ValueError('privileged state required for dense reward')
        self.arm = arm
        self.task = task
        self.precision = precision
        self.layout = layout
        self.variant = variant
        self.text = instruction(task, p)
        self.eye = None
        self.ended = True
        self.cache = {}
        self.last = None
        self.program = []
        self.a = v = factory(arm, config(station, placement, self.bound_seed, precision))
        if set(p.cameras) - set(v.cameras):
            raise ValueError('only the mounted camera pair can be used')
        self.authoring = planner(v)
        self.n = v.n
        self.c = v.c
        self.witness = Meter(v)
        self.grade = grade
        self.servo = Servo(v, p)
        self.action_space = self.servo.action_space
        obs = dict(instruction=spaces.Text(max_length=320, charset=set(self.text)), time_s=free(1))
        if p.has_rgb:
            obs['images'] = spaces.Dict(
                {
                    k: spaces.Box(0, 255, shape=built_in(v, k).shape(p.width), dtype=np.uint8)
                    for k in p.cameras
                }
            )
            obs['exposure_s'] = free(1)
        if p.observation != 'rgb':
            obs.update(
                q=free(v.n),
                dq=free(v.n),
                tcp=free(7),
                gripper=free(1),
                target_q=free(v.n),
                target_gripper=free(1),
            )
        if p.observation == 'rgb_proprio':
            obs['finger_q'] = free(2)
        if p.observation == 'state':
            obs.update(plug=free(7), socket=free(7))
        self.observation_space = spaces.Dict(obs)

    def _config(self, seed):
        if seed != self.bound_seed:
            raise ValueError('use a new layout for a new seed')
        return self.c

    def _load(self, c):
        raise RuntimeError('arm and sensor registration cannot change during an episode')

    def reset(self, *, seed=None, options=None):
        if seed is not None and valid_seed(seed) != self.bound_seed:
            raise ValueError('use openports.make for a new placement')
        return super().reset(seed=self.bound_seed, options=options)

    def sensor_contract(self, wrist):
        value = contract(self, wrist)
        if self.layout.startswith('opm1~'):
            from toolspace.contact import contract_with_mesh
            return contract_with_mesh(self, value)
        return value

    def _capture(self):
        p = self.protocol
        if self.eye is None:
            self.eye = Optics(self.a, p.width, p.samples, p.render_threads)
        return {cam: self.eye.capture(cam) for cam in p.cameras}
