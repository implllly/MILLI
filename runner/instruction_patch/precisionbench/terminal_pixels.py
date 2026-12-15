"""Counterfactual sensor audit. Changing only the text shall not leave any pixels or physics side channels."""
import hashlib
from .paircheck import *
from .terminal import PT,RETURN
def check(tag,width,first):
    p=ProtocolSpec(observation='rgb',start=first,command='joint',cameras=tuple(CAMERAS),width=width,samples=3,render_threads=2,hz=100,horizon=1)
    cases=[]
    for k,choice in enumerate(('low','centre','high')):
        e=make(PT,p,layout='forward',choice=choice)
        try:
            o,info=e.reset(seed=7401)
            assert not info and not e.fault and set(o)=={'instruction','images','time_s','exposure_s'}
            assert o['time_s'].item()==o['exposure_s'].item()==0.
            assert set(o['images'])==set(CAMERAS)
            pixels={a:hash_array(o['images'][a])for a in CAMERAS}
            assert len(set(pixels.values()))==3 and all(not im.flags.writeable and im.std()>5. for im in o['images'].values())
            v=dict(ordered_pose=hash_array(np.r_[e.a.d.qpos,e.a.d.qvel,e.a.d.ctrl]),images=pixels,spec=e.sensor_contract().calibration_sha256,
                 xml=hashlib.sha256(e.a.xml.encode()).hexdigest(),prefix=int(e.presteps))
            print(choice,width,first,v['ordered_pose'][:12],v['images']['head'][:12],o['instruction'],flush=True)
            cases.append(dict(goal=choice,text=o['instruction'],data=v))
        finally:e.close()
    assert len(set(d['text']for d in cases))==3
    assert all(d['data']==cases[0]['data']for d in cases)
    print('identical',first,width,flush=True)
    with (DIR/(tag+'-'+str(width)+'-'+first+'.json')).open('x')as f:json.dump(cases,f,ensure_ascii=False,indent=2)
if __name__=='__main__':check(sys.argv[1],int(sys.argv[2]),sys.argv[3])
