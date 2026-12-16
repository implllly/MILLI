"""Mechanical task generator. No trained model is consulted at reset or during grading."""
from contextlib import redirect_stdout
import io
import numpy as np
from scipy.spatial.transform import Rotation as Rot

ICSP='electronics.uno.icsp/v1'
USB_A='instrument.daq.type_a/v1'
USB_C='electronics.power.type_c/v1'
USB_C2='electronics.power.type_c/v2'
CATALOG={
 ICSP:('装好开发板的 2×3 排针。让六根针全部穿过孔位，塑料底座贴合，松爪并撤离。',
       'Seat the 2 by 3 header in the ICSP footprint. Pass all six pins through, seat its spacer flush, release and withdraw.'),
 USB_A:('将 USB-A 插头接到采集仪的 USB HOST 接口。插到底，松爪并撤离，避免碰到旋钮和其他接口。',
        'Connect the Type-A plug to USB HOST on the data acquisition unit. Seat it, release and withdraw. Avoid the knob and adjacent connectors.'),
 USB_C:('将 USB-C 插头插进测试板边缘的电源接口。松开并撤离，避免碰到夹具和板上元件。',
        'Connect the USB-C cable to the power jack at the edge of the test PCB. Release and withdraw. Avoid the clamps and components.')}
CATALOG[USB_C2]=CATALOG[USB_C]
FAMILIES={ICSP:'icsp',USB_A:'a',USB_C:'c',USB_C2:'c'}

def instruction(task,p):
    lead={('zh','feed'):'先从料架取件。',('en','feed'):'Pick the part from its holder. ',
        ('zh','handoff'):'从当前夹持位置开始。',('en','handoff'):'Start with the part in hand. '}
    return lead[p.language,p.start]+CATALOG[task][int(p.language=='en')]
def generate(task,precision,layout,variant,seed):
    if layout.startswith('fx2~'):
        from workpose.registered import configuration
        return configuration(task,precision,variant,layout)
    if precision not in ('screen','full','convergence'):raise ValueError('precision')
    if layout.startswith('wp1~'):
        from workpose.design import usb,parse
        if precision=='screen' or variant!='nominal':raise ValueError('use nominal full hardware')
        return usb(generate(task,precision,'fixture',variant,seed),parse(layout))
    if task==USB_A and layout in ('usb_left','usb_left_jitter'):
        from dataclasses import replace
        rhs=generate(task,precision,'fixture'if layout=='usb_left'else'jitter',variant,seed)
        return replace(rhs,hand='L')
    if layout not in ('fixture','jitter'):raise ValueError('layout')
    kind=FAMILIES[task]
    rng=np.random.default_rng(np.random.SeedSequence([int(seed),9214,tuple(CATALOG).index(task)]))
    def j(r):return float(rng.uniform(-r,r))if layout=='jitter'else 0.
    if kind=='icsp':
        from throughhole.model import Config
        changes={'nominal':{},'tight':dict(diameter=.93),'roomy':dict(diameter=1.01),
                 'missing':dict(miss=4),'bent':dict(bend=4,bend_mm=.20)}
        if variant not in changes:raise ValueError('header variant')
        return Config(X=408+j(4),Y=j(5),angle=-90+j(6),feed_x=-126+j(4),feed_y=-42+j(7),
            step={'screen':50,'full':25,'convergence':12.5}[precision],**changes[variant])
    from usbbay.workcell import plan
    if variant not in ('nominal','inverted'):raise ValueError('cable variant')
    # The shield detent of C is sensitive to resolution. Use the finer grid for scored work.
    dt={'screen':50,'full':25,'convergence':12.5}[precision]if kind=='a'else {'screen':25,'full':12.5,'convergence':6.25}[precision]
    opts=dict(item=kind,step_us=dt,invert=variant=='inverted',block_g=2.3,block_k=115000)
    if task==USB_C2:opts.update(shield='formed4')
    if kind=='a':
        opts.update(hand='R',X=404+j(3),Y=-14+j(4),angle=-36+j(3),span=-105+j(3),bias=40+j(3),ratio=100,padtau=.002,padimp=.8)
    else:
        opts.update(hand='L',X=392+j(4),Y=-8+j(4),angle=-55+j(4),span=-104+j(3),bias=16+j(3),ratio=50,padtau=.0012,padimp=.91)
    return plan(**opts)
def build(task,c):
    if task==ICSP:
        from throughhole.model import Station
        from throughhole.audit import Meter,grade
        x=Station(c);x.j=16;w=Meter(x);w.width=32
        return x,w,grade
    from usbbay.workcell import Live
    from usbbay.qualify import Witness,grade
    x=Live(c)
    return x,Witness(x),grade
def prefix(task,x,seed,advance):
    # No assignment to qpos after initial reset. Use the exact same observer during the physical pickup.
    c=x.c;rng=np.random.default_rng(np.random.SeedSequence([int(seed),30241,tuple(CATALOG).index(task)]))
    phi=rng.uniform(-np.pi,np.pi)
    radius=np.sqrt(rng.uniform(.65**2,3.75**2))
    a,b=radius*np.array([np.cos(phi),np.sin(phi)])
    with redirect_stdout(io.StringIO()):
        if task==ICSP:
            from throughhole.run import Load,vector
            r=Load(c,station=x);r.advance=advance
            cent=c.src;gap=6.45;yaw=rng.uniform(-4.,4.);k=rng.uniform(4.,11.)
            targets=[('lower',np.r_[cent,10.3,0.],.30),('take',np.r_[cent,gap,0.],.185),
                ('hold',np.r_[cent,gap,0.],.08),('raise',np.r_[cent+vector(18.),gap,0.],.32),
                ('swing',np.r_[0,0,18.,gap,yaw],.62),('hover',np.r_[a,b,k,gap,yaw],.38),
                ('transfer',np.r_[a,b,k,gap,yaw],.13)]
            for t,u,h in targets:
                if not r.move(t,u,h):raise RuntimeError(('prefix fault',t,r.flag))
            grip=r.buffer[-1][-1][:2];p,R=x.pose()
            pose=np.r_[p,Rot.from_matrix(R).as_rotvec(degrees=True)]
            if r.illegal or min(grip)<.005 or p[2]<3.2:raise RuntimeError('invalid physical pickup')
        else:
            from usbbay.bring import Trial
            class Carry(Trial):
                def factory(self,config):return x
            r=Carry(c);r.advance=advance
            dest=rng.uniform(-13.,-5.)
            r.run(dest)
            r.leg('transfer',[dest,a,b,0.],.24)
            r.leg('settle',[dest,a,b,0.],.125)
            pose=x.pose()
            if r.illegal or min(r.ob[-1][6])<.005 or pose[0]>-3.:raise RuntimeError('invalid physical pickup')
    return pose.tolist()
