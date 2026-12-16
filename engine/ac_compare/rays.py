"""Offline geometry readout for left-hand scenes. No score or policy access."""
from .at_port import *
import shutil
def capture_rays(layout,root,out):
    path=root/layout;dest=out/layout;dest.mkdir(parents=True,exist_ok=False)
    info=read(path/'record.json')
    assert info['trace']==h(path/'trace.npz')
    with np.load(path/'trace.npz',allow_pickle=False)as z:q=z['q'];t=z['t']
    env=open_cell(layout,'proprio','pose_base',271,50)
    try:
        env.reset(seed=info['seed']);a=env.a
        x=Frame(a,640,1,1)
        try:
            assert set(x.ids)==set(VIEWS)
            for f in ['shape.npz','scene.json']:shutil.copyfile(x.dd/f,dest/f)
            d=x.d;frames=[]
            for j in range(len(q)):
                d.qpos[:]=q[j];mj.mj_forward(a.m,d)
                coords=[d.body('utp%d'%i).xpos.copy()*1000. for i in range(a.c.cord)]
                tail=d.body('utp%d'%(a.c.cord-1)).xmat.reshape(3,3)[:,0]*x.end
                coords.append(coords[-1]-tail)
                transforms={n:matrix(d.body(n).xpos,d.body(n).xmat)for n in x.bodies}
                eyes={}
                for cam in x.ids:
                    v=d.camera(cam);mount=matrix(v.xpos,v.xmat)
                    check=path/('%d%s.json'%(j,{'head':'h','left_wrist':'w','right_wrist':'r'}[cam]))
                    if check.exists():
                        z=read(check)
                        assert z['mount']==mount and z['K']==x.K[cam] and z['trace']==info['trace']
                        assert h(check.with_suffix('.png'))==z['sha256']
                    eyes[cam]=dict(K=x.K[cam],mount=mount,reference=[640,480],photo=str(check)if check.exists()else'')
                frames.append(dict(idx=j,time=float(t[j]),eyes=eyes,cord=np.array(coords).tolist(),transforms=transforms))
            save(dest/'poses.json',dict(arm='ac',optics='mounted',control_hand='left',trial=layout,version=h(__file__),
                source=info['trace'],frames=frames))
            print('poses',layout,len(frames),flush=True)
        finally:x.close()
    finally:env.close()
if __name__=='__main__':capture_rays(sys.argv[1],Path(sys.argv[2]),Path(sys.argv[3]))
