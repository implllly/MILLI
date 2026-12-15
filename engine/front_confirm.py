"""H87. Exposure hypotheses from ID-only raster screens. Physical verification.
No change to camera configuration, view direction or rendering parameters.
"""
from front_layout import ROOT,Layout,LAYOUTS,sha
from dataclasses import asdict
import argparse,json
CANDIDATES={
    'face':Layout((.380,-.040),(.330,.060)),
    'inset':Layout((.390,-.080),(.405,-.015)),
    'front':Layout((.370,-.020),(.330,.060)),
    'open':Layout((.410,-.090),(.400,-.020)),
    'broad':Layout((.380,-.030),(.340,.060)),
    'near':Layout((.375,-.075),(.405,-.020))}
def initialize():
    assert not any(k in LAYOUTS and LAYOUTS[k]!=x for k,x in CANDIDATES.items())
    LAYOUTS.update(CANDIDATES)
