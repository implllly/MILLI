"""Choose machine poses from the installed head camera with both arms clear."""
from .layout import *
from .suite import parts
from dataclasses import replace
def rest(c,away=(65.,20.,28.,76.,-53.,32.)):
    a,b,z,e,f,h=away
    return np.r_[c.root-a,-b,z,12.,e,f,h]
def inspect(c,cmds):
    s=Cell(c);m=s.m;d=s.d
    goals=[c.world([x,y,z])*.001 for x,y,z in ((0.,0.,.72),(0.,3.1,1.),(0.,-3.1,1.),(c.root-.4,0.,.81),(c.root-c.grip,0.,.81),(17.,0.,1.4))]
    for k,v in enumerate(cmds):
        l,g,r=c.start()
        u=np.r_[l,g,r]
        hits=[];anch=None
        for t in np.linspace(0,1,27):
            f=v*(1.-t)+u*t
            try:s.setpair(f[:3],f[3],f[4:])
            except Exception as e:hits.append('ik');break
            if anch is None:anch=view(s,'head',goals)
            for pair,gap in zip(d.contact.geom,d.contact.dist):
                if max(m.geom_contype[pair])>=NEAR or set(m.geom_contype[pair])=={FINGER,TOOL}:hits.append(m.geom(pair[0]).name)
        print(c.X,c.Y,c.angle,k,np.round(np.array(pixels(s,'head'))[[0,1],:2],1).tolist(),anch,len(hits),hits[:1],flush=True)
if __name__=='__main__':
    for x,y,a in [(339.,-8.,-87.),(354.,3.,-87.),(365.,3.,-98.),(370.,4.,-99.),(362.,-9.,-95.),(369.,-15.,-90.),(385.,-4.,-105.)]:
        c=replace(Design(**parts('nominal')[0]),X=x,Y=y,angle=a)
        try:inspect(c,[rest(c,h)for h in [(65.,20.,28.,76.,-53.,32.),(94.,32.,36.,93.,-66.,38.),(78.,-3.,28.,94.,-37.,28.),(55.,-5.,21.,68.,-35.,26.)]])
        except Exception as e:print(x,repr(e))
