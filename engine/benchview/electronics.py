"""Station-specific dressing with a common industrial backdrop and the existing AC camera rig."""
def collect(G):
    global interface
    cfg=G['cfg']
    if cfg['task']=='wirepath':
        from wirepath import appearance as interface
    elif cfg['task']=='microstage':
        from microstage import appearance as interface
    elif cfg['task']=='datumplate':
        from datumplate import appearance as interface
    else:raise ValueError('unknown station')
    # A short shared library of primitives takes the same Blender context as the RGB worker.
    from usbbay import electronics as trim
    from railmount import appearance as parts
    from spindlering import appearance as machine
    trim.__dict__.update({k:v for k,v in G.items()if not k.startswith('_')})
    trim.I=G['Matrix'].Identity(4)
    paint=G['paint'];plain=G['plain']
    trim.ins=plain('Frame recess',(.009,.012,.015),.72,.018)
    trim.shade=paint('Rear channel graphite',(.047,.059,.063),.49,.234,17,depth=.016)
    trim.ss=paint('Zinc plate',(.451,.482,.478),.33,.87,8,(.08,.05,.01),.019,True)
    trim.alloy=paint('Rear enamel',(.487,.508,.513),.47,.23,6,depth=.017)
    if cfg.get('backwall','common')=='common':trim.lab()
    lib=dict(G)
    for n in ('I','tag','torx','cylinder','box','curve','loc','ins','shade','ss','alloy','FACE','AX'):
        lib[n]=getattr(trim,n)
    for n in ('transform','link','block','wheel','tag','curve','mesh','bevel','pi','I'):setattr(parts,n,lib[n])
    for n in ('paint','mesh','cos','sin','pi','bevel','Matrix','Vector','b','s'):setattr(machine,n,lib[n])
    lib.update(Group=parts.Group,disk=machine.disk,lathe=machine.lathe,turned=machine.turned,sphere=machine.sphere)
    interface.create(lib)
    interface.lighting()
def flex(x):
    interface.update(x)
