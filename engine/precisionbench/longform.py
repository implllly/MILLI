"""Long mechanical cycles. Preserve the older core replay byte-for-byte for archived experiments."""
from dataclasses import replace
import json
import numpy as np
from . import core
class LongProtocol(core.ProtocolSpec):
    """Opt-in duration of at most 240 s. All original observation/action rules still apply."""
    def validate(self):
        if not all(type(a)is int for a in (self.horizon,self.hz,self.stride)):raise ValueError('integer clocks')
        if not (1<=self.horizon<=self.hz*240):raise ValueError('duration')
        if self.has_rgb and not (1<=self.stride<=self.horizon):raise ValueError('stride')
        n=min(self.horizon,max(1000,self.hz*15))
        core.ProtocolSpec.validate(replace(self,horizon=n,stride=min(n,self.stride)))
        return self

def replay(path,render=True):
    with np.load(path,allow_pickle=False)as z:
        saved=json.loads(str(z['report']));spec=saved['config']
        if spec.get('timer')!='long-1':return core.replay(path,render)
        a=z['actions'];o=z['observations'];reward=z['rewards']
    n=saved['steps'];p=dict(spec['protocol']);p['cameras']=tuple(p['cameras'])
    validate_eyes=render or p['observation']not in ('rgb','rgb_proprio')
    if len(a)!=n or core.hash_array(a)!=saved['action_sha256']or len(reward)!=n:raise ValueError('corrupt action stream')
    if o.shape!=(n+1,)or core.fingerprint(tuple(map(str,o)))!=saved['observation_chain']:raise ValueError('corrupt observations')
    if not validate_eyes:p.update(observation='proprio',cameras=())
    env=core.make(spec['task'],LongProtocol(**p),**spec['options'])
    try:
        first,_=env.reset(seed=saved['seed'])
        if validate_eyes and core.fingerprint(first)!=o[0]:raise AssertionError('reset state')
        for i,u in enumerate(a):
            result,value,done,timeout,info=env.step(u)
            if value!=reward[i] or (done or timeout)!=(i+1==n):raise AssertionError(('end or reward',i))
            if validate_eyes and core.fingerprint(result)!=o[i+1]:raise AssertionError(('observation',i))
        if saved['metrics']!=env.report():raise AssertionError('mismatched mechanical witness')
        return dict(physics=True,observations=bool(validate_eyes),steps=n)
    finally:env.close()
