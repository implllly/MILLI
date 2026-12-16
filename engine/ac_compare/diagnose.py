"""Inspect observation, command and camera registrations. Never issues an action or requests a score."""
from . import connector
from dataclasses import asdict
from pathlib import Path
import sys,hashlib,json
from PIL import Image
import numpy as np
from precisionbench.adapters import describe,packet
from robot_views import AC_VIEWS, wrist_for
from precisionbench.core import hash_array
def inspect(out):
    out.mkdir(parents=True,exist_ok=False)
    m=json.loads(Path('ac-left.json').read_text())
    for k,h in m['files'].items():assert hashlib.sha256(Path(k).read_bytes()).hexdigest()==h
    records=[];seed=305003
    for (name,side,placement)in [('rj45',None,None),('rj45','R',None),('usb_a',None,None),('usb_a','L',None),
        ('usb_c',None,None),('icsp',None,None),('rj45','L','A'),('rj45','L','B'),('rj45','L','C'),('rj45','L','D')]:
        right=side=='R'or(name=='usb_a'and side is None)
        arm='R'if right else'L';wrist='right_wrist'if right else'left_wrist'
        tag=name+'-'+arm+(placement or '')
        x=connector(name,side,placement=placement,width=320,samples=4,threads=2)
        try:
            assert x.protocol.horizon==500 and x.protocol.start=='feed'
            assert wrist == wrist_for(x)
            cfg=describe(x,wrist)
            assert all(j.startswith('right_'if right else'left_')for j in cfg.joints)and len(cfg.joints)==8
            assert tuple(x.protocol.cameras)==AC_VIEWS
            meta=dict(tag=tag,system=asdict(cfg),spec=x.specification(),images={})
            if placement is None:
                obs,info=x.reset(seed=seed)
                assert x.idx==0 and not info and x.observation_space.contains(obs)
                assert tuple(obs['images'])== AC_VIEWS and not set(obs).intersection({'socket','actor_input','plug','leaf_rad'})
                bridge=packet(obs,wrist)
                assert bridge['observation/state'].shape==(8,)and bridge['prompt']==obs['instruction']
                for k,y in obs['images'].items():
                    assert y.shape==(240,320,3)and y.dtype==np.uint8 and np.std(y)>15.
                    f=out/(tag+'-'+k+'.png');Image.fromarray(y).save(f)
                    meta['images'][k]=dict(array=hash_array(y),sha=hashlib.sha256(f.read_bytes()).hexdigest())
            records.append(meta)
            print(tag,meta['spec']['options']['layout'],cfg.joints[0],len(meta['images']),flush=True)
        finally:x.close()
    assert records[0]['spec']['options']['layout']=='left_inline'
    assert records[2]['spec']['options']['layout']=='fixture'
    assert records[3]['spec']['options']['layout']=='usb_left'
    assert all(records[i]['system']==records[0]['system']for i in (6,7,8,9))
    extras=[]
    for name,side in [('rj45','L'),('usb_a','L'),('usb_a','R')]:
        x=connector(name,side,jitter=True,observation='proprio',command='delta_tool',hz=20)
        try:
            first,_=x.reset(seed=seed);config=asdict(x.c);start=x.a.d.qpos.copy()
            second,_=x.reset(seed=seed);assert asdict(x.c)==config
            np.testing.assert_array_equal(start,x.a.d.qpos)
            assert x.observation_space.contains(second)and 'images'not in second and 'socket'not in second
            x.reset(seed=seed+1);assert asdict(x.c)!=config
            extras.append(dict(name=name,arm=side,seed=seed,config=config,initial=hash_array(start)))
        finally:x.close()
    l,r=[u['config']for u in extras[1:]]
    assert l['hand']=='L'and r['hand']=='R'and dict(l,hand='R')==r
    for bad in [dict(name='rj45',side='R',placement='A'),dict(name='usb_c',side='R'),dict(name='icsp',side='R')]:
        try:obj=connector(**bad)
        except ValueError:continue
        obj.close();raise AssertionError(bad)
    report=dict(seed=seed,records=records,repeat=extras,install=hashlib.sha256(Path('ac-left.json').read_bytes()).hexdigest())
    (out/'diagnose.json').write_text(json.dumps(report,indent=2))
    print('inspection complete',len(records),len(extras),flush=True)
if __name__=='__main__':inspect(Path(sys.argv[1]))
