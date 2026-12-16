"""Reset-only sensor and policy contract check. No action or scoring."""
import json,sys,hashlib
import numpy as np
from dataclasses import asdict
from pathlib import Path
from PIL import Image
from precisionbench import ProtocolSpec,make
from precisionbench.core import hash_array
from precisionbench.ethernet import TASK
from precisionbench.adapters import describe,packet
from robot_views import AC_VIEWS, wrist_for

def right(*, archived=False):
    # The input reference file predates the full mounted profile.
    cameras=('head','right_wrist') if archived else AC_VIEWS
    e=make(TASK,ProtocolSpec(command='joint',hz=50,horizon=1,cameras=cameras,
                             width=640),arm='ac',layout='fixture',precision='full')
    try:return asdict(describe(e,wrist_for(e)))
    finally:e.close()
def main(out,rightpath,layout):
    from ac_compare.front import open_cell,optics,VIEWS
    out.mkdir(parents=True,exist_ok=False)
    base=json.loads(rightpath.read_text())
    assert json.loads(json.dumps(right(archived=True)))==base
    assert right()['joints']==tuple(base['joints'])
    for cameras in [('head','free')]:
        try:
            e=make(TASK,ProtocolSpec(cameras=cameras),arm='ac',layout=layout,precision='full')
        except ValueError as err:
            assert 'camera is not installed'in str(err),err
        else:
            e.close()
            raise AssertionError(cameras)
    e=open_cell(layout,samples=8)
    try:
        seed=305003;obs,info=e.reset(seed=seed)
        m=e.a.m
        assert not info and e.idx==0 and e.exposures==len(VIEWS) and e.observation_space.contains(obs)
        assert tuple(obs['images'])==VIEWS and all(k not in obs for k in ('actor_input','plug','socket','leaf_rad','latch_rad'))
        assert all(m.body(int(m.cam_bodyid[m.camera(n).id])).name==optics()[n]['parent']for n in VIEWS)
        assert e.f.K=={k:v['K'] for k,v in optics().items()}
        cfg=describe(e,'left_wrist')
        assert cfg.calibration_sha256!=base['calibration_sha256']and all('left' in j for j in cfg.joints)
        bridge=packet(obs,'left_wrist')
        assert bridge['observation/state'].shape==(8,)and bridge['prompt']==obs['instruction']
        d=dict(seed=seed,layout=layout,options=e.specification(),base=base,system=asdict(cfg),
               install=hashlib.sha256(Path('ac-left.json').read_bytes()).hexdigest(),
               sensors=optics(),frames={},obs=sorted(obs),rejected=['free'])
        for name,x in obs['images'].items():
            assert x.shape==(480,640,3)and x.dtype==np.uint8 and np.std(x)>20.
            key='observation/'+('wrist_'if name!='head'else'')+'image'
            source=bridge if name=='head' else packet(obs,name)
            assert source[key].shape==(224,224,3)
            Image.fromarray(x).save(out/(name+'.png'))
            d['frames'][name]=dict(color=hash_array(x),processed=hash_array(source[key]),
                       png=hashlib.sha256((out/(name+'.png')).read_bytes()).hexdigest())
        (out/'contract.json').write_text(json.dumps(d,indent=2))
        print('verified',layout,VIEWS,cfg.joints,'legacy right joints preserved')
    finally:e.close()
if __name__=='__main__':main(Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3])
