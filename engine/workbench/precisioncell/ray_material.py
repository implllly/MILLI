"""Microfacet workshop materials. Used only inside the CPU Cycles subprocess."""
import bpy as b
from mathutils import Vector,Matrix
from math import pi,cos,sin,sqrt
import math, numpy as np
from pathlib import Path
s=b.context.scene
def metal(name,color,rough,metallic,scale,grain,width,irregular=.25):
    mat=b.data.materials.new(name)
    mat.use_nodes=True
    nt=mat.node_tree
    nodes=nt.nodes
    bs=nodes.get('Principled BSDF')
    bs.inputs['Base Color'].default_value=(*color,1)
    bs.inputs['Metallic'].default_value=metallic
    bs.inputs['Roughness'].default_value=rough
    def node(t,**values):
        k=nodes.new(t)
        for a,v in values.items():k.inputs[a].default_value=v
        return k
    def link(a,out,c,inp):
        nt.links.new(a.outputs[out],c.inputs[inp])
    coords=node('ShaderNodeTexCoord')
    mapping=node('ShaderNodeMapping',Scale=scale)
    link(coords,'Object',mapping,'Vector')
    noise=node('ShaderNodeTexNoise',Scale=grain,Detail=3.,Roughness=.68,Distortion=.02)
    link(mapping,'Vector',noise,'Vector')
    bump=node('ShaderNodeBump',Strength=.30,Distance=width)
    link(noise,'Fac',bump,'Height')
    link(bump,'Normal',bs,'Normal')
    # Independent grime at a wider scale. The two contribute only to roughness.
    noise2=node('ShaderNodeTexNoise',Scale=.52,Detail=6.,Roughness=.71,Distortion=1.2)
    link(coords,'Object',noise2,'Vector')
    mix=node('ShaderNodeMixRGB',Fac=irregular)
    link(noise,'Fac',mix,'Color1');link(noise2,'Fac',mix,'Color2')
    rg=node('ShaderNodeMapRange')
    rg.inputs['From Min'].default_value=.22
    rg.inputs['From Max'].default_value=.78
    rg.inputs['To Min'].default_value=max(.035,rough-.11)
    rg.inputs['To Max'].default_value=rough+.15
    link(mix,'Color',rg,'Value');link(rg,'Result',bs,'Roughness')
    return mat
def apply(o,mat):
    o.data.materials.append(mat)
    return o
def mesh(name,vs,fs,mat):
    data=b.data.meshes.new(name)
    data.from_pydata(vs,[],fs)
    data.update()
    obj=b.data.objects.new(name,data)
    s.collection.objects.link(obj)
    return apply(obj,mat)
def bake_scale(o):
    # Blender 4.0 STL imports can retain extra mesh users. Apply the exact
    # scale only to the newly imported visual, never to other selected links.
    if b.app.version[:2] == (4,0):
        if o.data.users>1:
            o.data=o.data.copy()
        o.data.transform(Matrix.Diagonal((*o.scale,1.)))
        o.scale=(1.,1.,1.)
        o.data.update()
    else:
        b.ops.object.transform_apply(location=False,rotation=False,scale=True)


def bevel(o,w,segments=3):
    if hasattr(o.data,'use_auto_smooth'):
        o.data.use_auto_smooth=True
    mod=o.modifiers.new('Edge break','BEVEL')
    mod.width=w
    mod.segments=segments
    mod.harden_normals=True
    mod.limit_method='ANGLE'
    nm=o.modifiers.new('Face normals','WEIGHTED_NORMAL')
    nm.keep_sharp=True
    return o
def cyl(rad,height,xyz,mat,n=96):
    b.ops.mesh.primitive_cylinder_add(vertices=n,radius=rad,depth=height,location=xyz)
    return apply(b.context.object,mat)
def cut(o,tool):
    b.context.view_layer.objects.active=o
    mod=o.modifiers.new('Machining','BOOLEAN')
    mod.operation='DIFFERENCE';mod.solver='EXACT';mod.object=tool
    b.ops.object.modifier_apply(modifier=mod.name)
    b.data.objects.remove(tool,do_unlink=True)
def light(name,pos,target,power,sx,sy,rgb):
    data=b.data.lights.new(name,'AREA')
    data.shape='RECTANGLE';data.size=sx; data.size_y=sy
    data.energy=power;data.color=rgb
    o=b.data.objects.new(name,data)
    s.collection.objects.link(o)
    o.location=pos
    o.rotation_euler=(Vector(target)-Vector(pos)).to_track_quat('-Z','Y').to_euler()
def patina(mat,tint):
    nt=mat.node_tree;nodes=nt.nodes
    bs=nodes.get('Principled BSDF')
    def node(n,**args):
        o=nodes.new('ShaderNode'+n)
        for key,val in args.items():o.inputs[key].default_value=val
        return o
    def link(a,out,b,inp):nt.links.new(a.outputs[out],b.inputs[inp])
    coords=node('TexCoord')
    varying=node('TexNoise',Scale=2.7,Detail=5.,Roughness=.76,Distortion=.9)
    link(coords,'Object',varying,'Vector')
    ramp=node('ValToRGB')
    ramp.color_ramp.elements[0].position=.26
    ramp.color_ramp.elements[0].color=(*(c*.55 for c in tint),1.)
    ramp.color_ramp.elements[1].position=.75
    ramp.color_ramp.elements[1].color=(*(c*1.45 for c in tint),1.)
    link(varying,'Fac',ramp,'Fac')
    link(ramp,'Color',bs,'Base Color')
    axis=node('Mapping',Scale=(.035,1,.92),Rotation=(.02,.2,-.47))
    link(coords,'Object',axis,'Vector')
    scratches=node('TexNoise',Scale=13.,Detail=2.,Roughness=.54)
    link(axis,'Vector',scratches,'Vector')
    alpha=node('MapRange')
    alpha.inputs['From Min'].default_value=.72;alpha.inputs['From Max'].default_value=.79
    link(scratches,'Fac',alpha,'Value')
    scratch_bump=node('Bump',Strength=.52,Distance=.004)
    link(alpha,'Result',scratch_bump,'Height')
    link(nodes.get('Bump'),'Normal',scratch_bump,'Normal')
    link(scratch_bump,'Normal',bs,'Normal')
    mix=node('MixRGB')
    link(alpha,'Result',mix,'Fac');link(ramp,'Color',mix,'Color1')
    mix.inputs[2].default_value=(.56,.53,.49,1.)
    link(mix,'Color',bs,'Base Color')
"""H132. Candidate jaw finishes, before looking at the validation episode."""
# (Base color, specular IOR level, metallic, roughness displacement, scratch color)
# None preserves the H119 source exactly.
FINISH=(None,
 ((.023,.025,.027),.38,.79,.06,(.26,.27,.28)),
 ((.010,.012,.012),.28,.82,.13,(.18,.19,.19)),
 ((.004,.006,.005),.23,.93,.10,(.15,.165,.16)),
 ((.006,.009,.006),.12,.50,.17,(.14,.145,.14)),
 ((.0025,.0045,.0035),.066,.61,.19,(.085,.09,.088)))
class Coating:
    def __init__(self,mat):
        self.mat=mat
        bs=mat.node_tree.nodes.get('Principled BSDF')
        mix=bs.inputs['Base Color'].links[0].from_node
        ramp=mix.inputs[1].links[0].from_node.color_ramp
        self.ramp=[x for x in ramp.elements]
        assert len(self.ramp)==2
        self.scratch=mix.inputs[2]
        node=bs.inputs['Roughness'].links[0].from_node
        assert node.type=='MAP_RANGE'
        self.bounds=[(node.inputs[t],node.inputs[t].default_value)for t in ('To Min','To Max')]
        self.spec=bs.inputs['Specular IOR Level']
        self.metal=bs.inputs['Metallic']
    def set(self,idx):
        tint,spec,metal,shift,scratch=FINISH[idx]
        for k,x in zip((.55,1.45),self.ramp):x.color=(*(v*k for v in tint),1.)
        self.scratch.default_value=(*scratch,1.)
        self.spec.default_value=spec;self.metal.default_value=metal
        for inp,base in self.bounds:inp.default_value=min(.91,base+shift)
