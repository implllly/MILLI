"""Out-of-family dimensions and contact surfaces. Do not use for training.
Each row is an alternative drawing for a physical component, in millimetres.
"""
import numpy as np
PROFILES={
 'sort':{
 'red':[(17,24,20),(25,15,23),(18,18,16),(26,22,25)],
 'blue':[(17,17,15),(24,24,20),(20,20,22),(26,26,16)],
 'gold':[(24,24,21),(19,19,19),(25,25,16),(17,17,21)]},
 'tower':{
 'green':[(25,25,24),(26,26,24),(27,26,24),(26,25,24)],
 'blue':[(21,21,24),(25,19,24),(23,25,24),(26,22,24)],
 'red':[(18,18,24),(21,16,24),(18,24,24),(20,20,24)]},
 'bridge':{
 'red':[(24,19,23),(17,21,23),(20,18,23),(17,22,23)],
 'blue':[(19,24,23),(22,16,23),(20,23,23),(24,17,23)],
 'beam':[(84,17,12),(91,22,17),(88,16,18),(95,16,20)]},
 'socket':{
 'tab':[(31,11,22),(37,16,23),(26,15,25),(34,12,21)],
 'washer':[(30,30,14),(23,23,20),(32,32,18),(28,28,13)]},
 'drawer':{'fuse':[(25,16,20),(26,23,17),(19,24,20),(17,18,20)]},
 'case':{'chip':[(21,23,19),(27,17,19),(17,24,19),(25,16,19)]},
 'hanoi':{
 'small':[(19,19,13),(23,23,13),(20,20,13),(25,25,13)],
 'medium':[(27,27,13),(32,32,13),(25,25,13),(29,29,13)],
 'large':[(34,34,13),(40,40,13),(32,32,13),(41,41,13)]}}
def draw(s,key,base):
    return PROFILES[s.task.scene][key][s.index%4] if s.split=='objects' else base
def replace(s,n,size,mass):
    d=draw(s,n,size)
    factor=np.prod(d)/np.prod(size)
    return d,mass*float(factor)
