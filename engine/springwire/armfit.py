"""Full-link and mounted tool clearance, independent of policy evaluation."""
from .cell import *
class Pair(Arms):
    def __init__(self,c,full=False):
        self.c=c
        a=Bench(c,robot());a.setup()
        if full:a.station(True)
        else:
            p=body(a.w,'terminal',c.at)
            addrot(p,c.R);a.inlet(p);a.core(p);a.incoming(True)
        self.xml=xml.tostring(a.root,encoding='unicode')
        m=a.model()
        super().__init__(m)
        self.names=[m.geom(j).name for j in range(m.ngeom)]
        assert m.nu==16 and m.neq==0
    def desired(self,left,right,prev=None):
        return np.r_[self.one(self.c,0,left,None if prev is None else prev[:8]),self.one(self.c,1,right,None if prev is None else prev[8:])]
    def pose(self,left,right,carry=False,prev=None):
        c=self.c;m=self.m;d=self.d
        q=self.desired(left,right,prev)
        d.qpos[:16]=q;d.ctrl[:]=q
        if carry:d.joint('floating').qpos[:3]=mm(c.world(left[:3]))
        mj.mj_forward(m,d)
        ctr=np.mean([d.site('clip%d'%j).xpos for j in (0,1)],axis=0)
        err=(c.R.T@(ctr*1.e3-c.at)-[0.,0.,c.hold]-left[:3])
        pen=c.R.T@(d.site('vertex').xpos*1.e3-c.at)-right[:3]
        np.testing.assert_allclose(np.r_[err,pen],np.zeros(6),atol=2.e-5)
        for j in ('clip0','clip1','vertex'):np.testing.assert_allclose(c.R,d.site(j).xmat.reshape(3,3),atol=3.e-8)
        return q
    def hits(self,skip=()):
        m=self.m;d=self.d
        return {self.names[i]+'/'+self.names[j]:round(-v*1.e3,5)for (i,j),v in zip(d.contact.geom,d.contact.dist)
                if not set([self.names[i],self.names[j]])&set(skip)}
def basic(c):
    x=Pair(c);q=None
    print('cell',x.m.ngeom,x.m.nmeshface,x.m.nq,x.m.nv,flush=True)
    for j,(a,b)in enumerate(zip(points(c,0),[points(c,1)[0]]*3+list(points(c,1)[1:]))):
        q=x.pose(np.r_[a,15.32 if j<2 else c.margin+.007],np.r_[b,22.],j>=2,q)
        print(j,np.round(q,3),str(x.hits())[:243],flush=True)
if __name__=='__main__':basic(Cell(**(json.loads(sys.argv[1])if len(sys.argv)>1 else {})))
