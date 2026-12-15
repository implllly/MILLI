"""Precommitted reference set. No controller training. The recipe never consults the grades."""
from .record import *
def deck(**d):return Deck(**{'cradle':True,'ratio':12.,**d})
def route(**p):return Recipe(**{'gentle':True,'bite':.86,'slide_z':.015,'slide_y':.536,'offset_x':.002,'release_gap':27.79,'guide_z':.68,'approach':1.42,**p})
def cycle(**p):return route(**{'mode':'cycle','tail':.24,'reg_x':.025,**p})
def add(a,label,name,d=None,p=None,matched=None,**kw):
    a.append(dict(key=label+str(len(a)+1).zfill(2),name=name,design=asdict(d or deck()),recipe=asdict(p or route()),matched=matched,**kw))
def standard():
    a=[]
    for j in (1,0,2):add(a,'C','seat',deck(target_slot=j),route())
    for j in (1,0,2):add(a,'C','cycle',deck(target_slot=j),cycle())
    add(a,'C','extraction',p=route(mode='extract'))
    add(a,'C','stop_after_transfer',p=route(mode='hover'))
    add(a,'C','leave_held',p=route(mode='held'))
    add(a,'C','clamp_held_open',p=route(mode='open'))
    add(a,'C','wrong_front',p=route(slot=2))
    add(a,'C','wrong_rear',p=route(slot=0))
    add(a,'C','withdraw_without_shifting',p=cycle(nudge=0.))
    add(a,'C','early_lift',p=route(pull=2.3))
    add(a,'C','failure_to_open',p=route(lever=.006))
    add(a,'C','weak_pinch',p=route(bite=-.41))
    add(a,'C','exit_blocked',p=route(release_gap=30.25))
    add(a,'C','grip_too_low',p=route(pick_z=-.316))
    add(a,'C','loaded_shift',p=route(offset_x=.78))
    add(a,'C','wrong_angle',p=route(roll=1.9))
    add(a,'C','early_release',p=route(slide_z=.792))
    add(a,'C','short_approach',p=route(gentle=False))
    add(a,'C','first_design',d=Deck(),p=Recipe())
    add(a,'C','retaining_edge',d=deck(ratio=3.),p=Recipe(slide_z=.015,slide_y=.062,offset_x=.042,bite=.86))
    return a
def factors():
    a=[]
    for name,d in [
        ('reversed',dict(flip=1)),('wrong_serial',dict(serials=(5,6,4))),('absent_roller',dict(missing=True)),
        ('jammed',dict(jam=True)),('no_spring',dict(spring=0.)),('broken_preload',dict(offset=.0)),
        ('double_slide',dict(twin=1,upper=1.42)),('double_neighbor',dict(twin=0,upper=1.42)),
        ('extra_hold',dict(overlap=12.4)),('no_lip',dict(cradle=False)),('low_friction',dict(shoe_mu=.18)),
        ('front_slot',dict(target_slot=2)),('rear_slot',dict(target_slot=0))]:
        add(a,'D',name,deck(**d),matched='C01')
    for field,values in [
        ('thick',[.88,.94,.98,1.02,1.06,1.12]),('width',[25.76,25.88,26.12,26.20]),('length',[75.,75.5,75.88,76.12,76.5,77.]),
        ('spring',[.0095,.019,.065,.105]),('upper',[.052,.128,.215]),('support_mu',[.095,.47,.74])]:
        for v in values:add(a,'D',field,deck(**{field:v}),matched='C01',factor=field,value=v)
    return a
if __name__=='__main__':
    for g in sys.argv[1:]:
        a={'C':standard,'D':factors}[g]()
        if g=='C':deps={str(p):sha(p)for p in sorted((OUT/'pilots').glob('*.npz'))}
        else:deps={str(STORE/'C01'/'summary.json'):sha(STORE/'C01'/'summary.json')}
        schedule(g,a,'microstage/designs.py',deps)
