"""Rigid geometry follows the recorded body transforms. Blender coordinates are mm."""
import math
def attach(G,hw):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global wire
    wire=None
    assets=np.load(folder/'shape.npz')
    cfg = G['cfg']
    arm=cfg['arm'];coats={}
    def exterior(g):
        key=g['mat']+str(g['rgba'])
        if key not in coats:
            color=np.clip(g['rgba'][:3],0.,1.)
            if max(color)-min(color)<.09:
                # Source material categories; moderate black and white levels for the studio.
                col=np.clip(np.array(color)**1.93*.76+.011,.018,.71)*np.array([.966,.981,1.0])
            else:col=np.power(color,2.06)*.91+.008
            dark=col.mean()<.14
            coats[key]=paint(arm+' | '+g['mat'],tuple(col),.39 if dark else .345,.49 if dark else .12,
                             10,(.35,.65,1),.017,False)
        return coats[key]
    for g in cfg['shapes']:
        kind=g['type'];parent=g['body'];name=g.get('name','')or parent
        if kind=='robot':continue
        t=Matrix(g['T']);size=g['sz'];ty=g['kind']
        if kind=='open':mat=exterior(g)
        elif kind=='inside':mat=hw.ins
        elif name.startswith(('mould','collar','boot')):mat=hw.blue
        elif name.startswith('blade'):mat=hw.gold
        else:mat=hw.pcmat
        if ty==7:
            j=g['mesh'];v=assets['v%d'%j];f=assets['f%d'%j]
            o=mesh(name,v.tolist(),f.tolist(),mat)
            if kind=='open':
                # Preserve sharp creases while smoothing contiguous surfaces.
                if hasattr(o.data,'set_sharp_from_angle'):
                    o.data.polygons.foreach_set('use_smooth',np.ones(len(f),dtype=np.bool_))
                    o.data.set_sharp_from_angle(angle=.56)
                elif hasattr(o.data,'use_auto_smooth'):
                    o.data.polygons.foreach_set('use_smooth',np.ones(len(f),dtype=np.bool_))
                    o.data.use_auto_smooth=True
                    o.data.auto_smooth_angle=.56
            else:bevel(o,.034,3)
        elif ty==6:
            rad=.059
            if kind=='inside':rad=.048
            if name=='mould':rad=1.11
            if name=='collar':rad=.62
            if name in ['shaft','web']:rad=.15
            if name in ['beam','release_pad','root']:rad=.18
            o=block(name,size,mat,rad)
        elif ty==5:o=wheel(name,size[0],size[1],mat,.28,n=56)
        else:raise ValueError(g)
        link(o,parent,t)
    for j in range(8):
        x=hw.curve(hw.I,'Leaf contact',[(0,0,0),(7.6,-1.22,0),(8.82,-1.73,0),(9.57,-1.595,0),(10.7,-.97,0)],.204,hw.gold,True)
        link(x,'leaf%d'%j,Matrix.Identity(4))
    wirecolors=[(.86,.72,.51),(.78,.191,.024),(.64,.79,.46),(.043,.144,.551),(.70,.8,.89),(.03,.41,.10),(.70,.57,.44),(.28,.097,.042)]
    copper=plain('IDC clip',(.58,.17,.05),.265,.73)
    for j,col in enumerate(wirecolors):
        z=(j-3.5)*1.02
        t=plain('Jacket stripe',col,.48,.045)
        x=hw.curve(hw.I,'Insulated wire',[(-22.,.21,.35*z),(-13.,.67,.68*z),(-8.,1.94,z),(-1.24,2.16,z)],.381,t)
        link(x,'plug',hw.I)
        link(wheel('Core',.206,.178,copper,.01,n=24),'plug',transform((-1.13,2.16,z),hw.AX))
        link(block('Crimp',(.26,.48,.21),copper,.05),'plug',transform((-4.1,2.51,z)))
    for j in range(4):
        for h in (-1,1):
            link(block('Grip ribs',(.37,.145,4.365),hw.blue,.11),'plug',transform((-24.8-j*1.76,5.103*h,0)))
    for j in range(3):
        link(wheel('Anti-kink sleeve',4.72-.72*j,.37,hw.blue,.11,n=48),'plug',transform((-35.05-4.12*j,0,0),hw.AX))
    x=hw.tag(hw.I,'CAT.6',(-27.,0,6.283),2.58,ink,'top',True)
    link(x,'plug',x.matrix_world.copy())
    if cfg['cord']:
        wire=hw.curve(hw.I,'Dynamic UTP lead',[(-20.*j,0,0)for j in range(cfg['cord']+1)],2.925,hw.blue)
    if cfg['cord']>=10:
        end='utp%d'%(cfg['cord']-1)
        length=cfg['endLength']
        link(wheel('Batch ID',2.974,9.8,silk,.049,n=40),end,transform((-length+12.,0.,0.),hw.AX))
        stamp=hw.tag(hw.I,'NET   05',(-length+12.,0.,2.99),2.16,black,'axial',True)
        link(stamp,end,stamp.matrix_world.copy())
        for j,col in enumerate(wirecolors):
            zz=math.sin(j*math.pi*.25)*1.65
            yy=math.cos(j*math.pi*.25)*1.65
            t=plain('Insulation at free end',col)
            link(wheel('Wire end',.48,.08,t,.01,n=16),end,transform((-length-.08,yy,zz),hw.AX))
            link(wheel('Conductor cross section',.206,.04,copper,.01,n=16),end,transform((-length-.16,yy,zz),hw.AX))
    if arm!='ac':
        x,y,z=np.array(cfg['base'])*1000.
        if z>0:
            center, size = cfg.get('mount_plate', ((x, y, z * .5), (169., 169., z)))
            hw.box(hw.I,'Interface plate',center,size,plate,.79)
            z = size[2]
            for i in [-1,1]:
                for j in [-1,1]:hw.torx(hw.I,(x+72*i,y+72*j,z+.15),3.,True,.314*j)
    assets.close()
def update(x):
    if wire is not None:
        sp=wire.data.splines[0]
        assert len(sp.bezier_points)==len(x['cord'])
        for p,v in zip(sp.bezier_points,x['cord']):p.co=v
        wire.data.update_tag()
