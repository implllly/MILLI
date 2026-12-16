"""Public, feed-start ICSP environment backed by PrecisionBench Assembly."""

from functools import lru_cache
import copy
import numpy as np
from gymnasium import spaces

from precisionbench.assembly import Assembly
from precisionbench.fixtures import ICSP, instruction
from precisionbench.ethernet import free
from throughhole.audit import grade
from openports.servo import Servo
from workpose.design import valid_seed
from openports.scene import LINKS
from .design import DIAMETERS, FAULTS, DT, parse
from .planning import select
from .scene import Header
from .senses import camera, contract, PairServo
from .build import Meter


@lru_cache(maxsize=12)
def _cold(layout, arm, hand='auto'):
    # Only immutable configuration inputs. No MuJoCo data retained between instances.
    return select(layout, arm, hand=hand).report


def author(layout, arm, hand='auto'):
    return copy.deepcopy(_cold(layout, arm, hand))


def attached(layout, arm):
    from robot_views import AC_VIEWS
    return AC_VIEWS if arm == 'ac' else ('head', LINKS[arm])


class Bay(Assembly):
    def __init__(self, protocol, *, task, arm, layout, precision='full', variant='nominal'):
        self.protocol = p = protocol.validate()
        from robot_views import check_hand
        pose, _, end = layout.rpartition('~')
        hand = end if end in ('left', 'right') else 'auto'
        check_hand(hand, arm)
        where, self.bound_seed = parse(layout if hand == 'auto' else pose, arm)
        if task != ICSP or variant not in set(DIAMETERS) | set(FAULTS) or precision not in DT:
            raise ValueError('unrecognized ICSP case')
        if p.start != 'feed' or p.command == 'policy_local':
            raise ValueError('open feeder start with public SI controls only')
        if p.hz > 200 or p.horizon / p.hz > 15.0:
            raise ValueError('maximum control rate 200 Hz and duration 15 s')
        if p.reward == 'privileged_dense' and p.observation != 'state':
            raise ValueError('dense feedback requires explicit state access')
        if set(p.cameras) - set(attached(where, arm)):
            raise ValueError('unmounted camera on this carrier')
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
        self.authoring = author(where, arm, hand)
        rec = self.authoring['selected']
        self.a = v = Header(where, arm, rec['hand'], variant, precision)
        if v.cameras != attached(where, arm):
            raise ValueError('mounted cameras do not match the registered carrier')
        v.ready = np.array(rec['q0']), rec['open_mm']
        v.reset()
        if v.d.ncon or v.d.time != 0.0:
            raise ArithmeticError('invalid open start')
        self.n = v.n
        self.c = v.c
        self.witness = Meter(v)
        self.grade = grade
        self.servo = PairServo(v, p) if v.dbl else Servo(v, p)
        self.action_space = self.servo.action_space
        space = dict(instruction=spaces.Text(max_length=320, charset=set(self.text)), time_s=free(1))
        if p.has_rgb:
            space['images'] = spaces.Dict(
                {
                    k: spaces.Box(0, 255, shape=camera(v, k).shape(p.width), dtype=np.uint8)
                    for k in p.cameras
                }
            )
            space['exposure_s'] = free(1)
        if p.observation != 'rgb':
            space.update(
                q=free(v.n),
                dq=free(v.n),
                tcp=free(7),
                gripper=free(1),
                target_q=free(v.n),
                target_gripper=free(1),
            )
        if p.observation == 'rgb_proprio':
            space['finger_q'] = free(2)
        if p.observation == 'state':
            space.update(plug=free(7), socket=free(7))
        self.observation_space = spaces.Dict(space)

    def reset(self, *, seed=None, options=None):
        if seed is not None and valid_seed(seed) != self.bound_seed:
            raise ValueError('make a new layout for a new seed')
        return super().reset(seed=self.bound_seed, options=options)

    def _config(self, seed):
        if seed != self.bound_seed:
            raise ValueError('seed')
        return self.c

    def _load(self, c):
        raise RuntimeError('fixed tool registration for the entire episode')

    def sensor_contract(self, wrist):
        return contract(self, wrist)

    def _capture(self):
        if self.eye is None:
            from .optical import Optics

            p = self.protocol
            self.eye = Optics(self.a, p.width, p.samples, p.render_threads)
        return {cam: self.eye.capture(cam) for cam in self.protocol.cameras}

    def _finish(self):
        result = super()._finish()
        result['v'] = 'precision-header-1'
        result['population'] = 'fault' if self.variant in FAULTS else 'assembly'
        return result
