"""Physics and policy plumbing tests, not claims of visual-policy performance."""
from . import *
from pathlib import Path
import numpy as np,sys
def demo(name,arm,precision='short'):
    p=ProtocolSpec(observation='state',cameras=(),command='policy_local',start='handoff',horizon=38)
    path=Path('experiments/rj45')/(name+'.npz')
    with Harness(make(TASK,p,arm=arm,precision=precision),CEM())as e:
        info=e.run(dict(l5=305000,ac=305003,panda=305002,piper=305001)[arm],save=path)
        print('CEM',info['metrics'],flush=True)
    print('replay',replay(path),flush=True)
def neutral(name,arm,obs,command,cam=(),precision='short',start='feed',layout='fixture',hz=20):
    p=ProtocolSpec(observation=obs,cameras=tuple(cam),command=command,start=start,horizon=4,hz=hz,width=192,samples=3,stride=2)
    log=[]
    class Planner:
        def act(self,o):
            assert 'images'in o or obs.startswith('proprio')or obs=='state'
            assert ('actor_input'in o)==(obs=='state')
            if obs=='rgb':assert set(o)=={'instruction','images','time_s','exposure_s'}
            assert not o['time_s'].flags.writeable
            log.append(set(o))
            return Invoke('policy','hold position',2)
    def echo(o):
        assert 'subtask'in o
        if 'images'in o:
            for k,v in o['images'].items():
                assert not v.flags.writeable and np.std(v)>5.
                print(k,v.shape,np.round([v.mean(),v.std()],3))
        if command=='joint':u=np.r_[o['q'],o['gripper']]
        elif command=='pose_base':u=np.r_[o['tcp'],o['gripper']]
        else:u=np.r_[np.zeros(6),.026]
        return np.stack([u,u,u])
    path=Path('experiments/rj45')/(name+'.npz')
    with Harness(make(TASK,p,arm=arm,precision=precision,layout=layout),Planner(),{'policy':echo})as h:
        info=h.run(880055,save=path)
        assert len(log)==2 and info['steps']==4 and not info['metrics']['inserted_and_retained']
        assert not info['metrics']['fault']
        print(arm,obs,command,cam,info['metrics'],flush=True)
    print(replay(path,render=not p.has_rgb),flush=True)
if __name__=='__main__':
    tag=sys.argv[1]
    if 'head' in sys.argv:neutral(tag,'l5','rgb','delta_base',('head','wrist_cam'),'full')
    elif 'ac' in sys.argv:demo(tag,'ac','full')
    elif 'full' in sys.argv:demo(tag,'l5','full')
    else:
        for i,(k,a) in enumerate(zip(['l5','ac','panda','piper'],['delta_tool','delta_base','pose_base','joint'])):
            neutral(tag+str(i),k,'proprio',a,layout='jitter')
        demo(tag,'l5')
