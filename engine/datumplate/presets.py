"""Named dimensional interventions. The environment does not read trial labels, positions or outcomes."""
from .station import design,OPTIONS
from dataclasses import replace
def variants():
    cases={}
    for name,v in [('d',{}),('b',dict(profile='round')),('r',dict(clock=90.))]:
        for i in (0,12,19,21,30,42,48,51,69,-12,-19,-21,-30,-42,-48,-51,-69):
            d=dict(spacing_error=i/1000.,**v)
            for n,dd in [(144,{}),(96,dict(density=96,refine=0)),(256,dict(density=256,refine=8,sides=384)),
                          (448,dict(density=448,refine=8,sides=768))]:
                cases[f'{name}{i:+d}um_n{n}']={**d,**dd}
    for h in (0,15,26,34,61,116,200,329):
        for a in (0,45,90):
            cases[f'normal_{h}um_a{a}']=dict(normal_error=h/1000.,clock=float(a))
    for i in range(3):
        for v in (0,21,26,40,46,60,61,107,110,-33,-150):
            heights=[.0]*3;heights[i]=v/1000.
            cases[f'pad{i}_{v}um']=dict(pad_error=tuple(heights))
        cases[f'omit{i}']=dict(omitted=i)
    cases['no_pin_drag']=dict(friction=.0)
    assert not set(cases)&set(OPTIONS)
    return cases
EXTENDED=variants()
def expanded(seed,layout,precision,variant):
    if variant in EXTENDED:
        c=replace(design(seed,layout,precision,'nominal'),**EXTENDED[variant])
        c.check()
        return c
    if variant in ('center','reference_mu','no_preturn','no_shift'):
        from .cause import apply
        if layout!='variable':raise ValueError('controlled factor requires variable layout')
        return apply(design(seed,layout,precision,'nominal'),None,variant)[0]
    return design(seed,layout,precision,variant)
