"""Public entry point for the opt-in AC-One hand comparison. Use only in a prepared checkout."""
def connector(name,side=None,*,placement=None,jitter=False,observation='rgb_proprio',command='joint',
              hz=50,horizon=None,language='zh',width=640,samples=8,threads=3,stride=1):
    """AC-One feed start with head and acting wrist only. Separate from the frozen release's scoring roster.
    Names: rj45, usb_a, usb_c, icsp. Side L or R denotes the calibrated arm, not screen direction.
    The default is left except on the frontal USB-A instrument. Placement tail and archival A-D only applies to left RJ45.
    """
    from precisionbench import make,ProtocolSpec
    from precisionbench.ethernet import TASK
    from precisionbench.fixtures import ICSP,USB_C2,USB_A
    tasks={'rj45':TASK,'usb_a':USB_A,'usb_c':USB_C2,'icsp':ICSP}
    loc={'tail':'left_inline','A':'left_across','B':'left_front','C':'left_center','D':'left_open'}
    if name not in tasks:raise ValueError('unknown connector')
    if side is None:side='R'if name=='usb_a'else'L'
    if side not in ('L','R')or side=='R'and name in ('usb_c','icsp'):
        raise ValueError('no corresponding physical station in the extension')
    if type(jitter)is not bool:raise ValueError('jitter must be bool')
    if name=='rj45'and side=='L':
        if placement is None:placement='tail'
        if placement not in loc:raise ValueError('placement must be tail, A, B, C or D')
        layout=loc[placement]+('_jitter'if jitter else'')
    else:
        if placement is not None:raise ValueError('placement applies only to the left RJ45')
        if name=='usb_a'and side=='L':layout='usb_left_jitter'if jitter else'usb_left'
        else:layout='jitter'if jitter else'fixture'
    cameras=('head','left_wrist'if side=='L'else'right_wrist')if observation in ('rgb','rgb_proprio')else()
    if horizon is None:horizon=hz*10
    if name=='rj45'and hz>50:raise ValueError('the RJ45 rate is at most 50 Hz')
    if name=='rj45'and horizon>hz*15:raise ValueError('at most 15 seconds')
    spec=ProtocolSpec(observation=observation,cameras=cameras,start='feed',command=command,
           width=width,samples=samples,render_threads=threads,hz=hz,language=language,horizon=horizon,stride=stride)
    return make(tasks[name],spec,arm='ac',precision='full',layout=layout)
