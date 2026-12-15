"""Adapt long instructions at registration, preserving the versioned motion/scoring sources and the exact prompts."""
from gymnasium import spaces
from functools import wraps
from .core import register
def sized(cls):
    @wraps(cls)
    def construct(*args,**kw):
        env=cls(*args,**kw)
        spec=env.observation_space['instruction']
        if isinstance(spec,spaces.Text)and len(env.text)>spec.max_length:
            env.observation_space['instruction']=spaces.Text(max_length=len(env.text),charset=spec.character_set)
        return env
    return construct

def register_spindle(name,factory):
    if name.startswith('machine.spindle.prove/'):factory=sized(factory)
    register(name,factory)
