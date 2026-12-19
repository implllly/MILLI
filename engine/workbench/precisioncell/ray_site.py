"""Additional physical appearance model. No changes to geometry for contact.
Project masked appearance from calibration A in *link-local coordinates*. The
texture moves with the link, including where it leaves the wrist camera view.
Use the optional left-jaw atlas only when the selected dataset has requested it.
No photograph of a test scene is used.
"""
from contextlib import ExitStack
import json


def near_clip_mm(camera, arm):
    # The front lens surfaces lie 4.17 mm ahead of each AC-One wrist origin.
    if camera == 'head':
        return 6.
    if camera in ('left_wrist', 'right_wrist') or arm == 'l5':
        return 5.
    return 3. if arm == 'piper' else 1.


def _assemble_ac(scene):
    """Read compiled link geometry or a legacy CAD-only scene description."""
    import os
    from pathlib import Path

    import numpy as np

    src, data, folder = scene['src'], scene['data'], scene['folder']
    originals = src.parents[1] / 'assets/acone/meshes'
    default = originals if originals.is_dir() else data / 'native'
    root = Path(os.environ.get('PRECISIONCELL_ROBOT_MESHES', default))
    with ExitStack() as stack:
        arrays = None
        for shape in scene['cfg']['shapes']:
            if shape['type'] != 'robot':
                continue
            name = shape['link']
            finger = name in ('right_link17', 'right_link18', 'left_link7', 'left_link8')
            if 'rgb' in shape:
                material = scene['plain'](name, shape['rgb'])
            elif finger:
                material = scene['jaw']
            else:
                material = scene['pale' if name in ('base_white', 'right_link13', 'left_link3') else 'base']
            if 'geometry' in shape:
                if arrays is None:
                    arrays = stack.enter_context(np.load(folder / 'ac_meshes.npz', allow_pickle=False))
                i = shape['geometry']
                obj = scene['mesh'](name, arrays[f'v{i}'].tolist(), arrays[f'f{i}'].tolist(), material)
            else:
                filename = name + '.STL'
                path = root / filename if (root / filename).is_file() else data / filename
                scene['b'].ops.wm.stl_import(filepath=str(path.resolve()), global_scale=1000.)
                obj = scene['b'].context.object
                scene['bake_scale'](obj)
                scene['apply'](obj, material)
            if finger:
                scene['bevel'](obj, .026, 2)
            scene['link'](obj, shape['body'], scene['Matrix'].Identity(4))


def setup(G):
    globals().update({n:v for n,v in G.items() if not n.startswith('_')})
    _assemble_ac(G)
    recipe=json.loads((data/'jaw.json').read_text())
    def finish(o,link_name):
        P=recipe[link_name]
        fx,fy,cx,cy=recipe['K']
        m=jaw.copy();o.data.materials[0]=m
        m.name='AC calibration A '+link_name
        nt=m.node_tree
        def node(name):return nt.nodes.new('ShaderNode'+name)
        def wire(x,y):nt.links.new(x,y)
        coords=node('TexCoord').outputs['Object']
        def calc(op,x,y):
            n=node('Math');n.operation=op
            for j,v in enumerate((x,y)):
                if isinstance(v,(float,int)):n.inputs[j].default_value=v
                else:wire(v,n.inputs[j])
            return n.outputs[0]
        def dot(row):
            dot=node('VectorMath');dot.operation='DOT_PRODUCT'
            wire(coords,dot.inputs[0])
            dot.inputs[1].default_value=row[:3]
            return calc('ADD',dot.outputs[1],row[3])
        x,y,z=[dot(r)for r in P]
        vector=node('CombineXYZ')
        wire(calc('ADD',calc('MULTIPLY',calc('DIVIDE',x,z),fx/640),(cx+.5)/640),vector.inputs[0])
        wire(calc('ADD',calc('MULTIPLY',calc('DIVIDE',y,z),-fy/480),1.-(cy+.5)/480),vector.inputs[1])
        im=node('TexImage');im.image=b.data.images.load(str(data/(link_name+'_finish.png')))
        im.extension='CLIP';im.interpolation='Linear'
        if link_name.startswith('left_') and cfg.get('left_finish')=='A252b':
            # Fade the footprint near the bottom of the recorded sensor, in material coordinates.
            # A hard last row would imprint a band on the dark faces at a different finger opening.
            import numpy as np
            px=np.empty(640*480*4,dtype=np.float32);im.image.pixels.foreach_get(px)
            a=px.reshape((480,640,4))
            t=np.clip((np.arange(480)-6.)/79.,0.,1.)
            a[:,:,3]*=(t*t*(3.-2.*t))[:,None]
            im.image.pixels.foreach_set(px);im.image.update()
        wire(vector.outputs[0],im.inputs[0])
        bs=nt.nodes.get('Principled BSDF')
        old=bs.inputs['Base Color'].links[0].from_node
        mix=node('MixRGB')
        wire(calc('MULTIPLY',im.outputs['Alpha'],.73),mix.inputs[0])
        wire(old.outputs[0],mix.inputs[1]);wire(im.outputs['Color'],mix.inputs[2])
        wire(mix.outputs[0],bs.inputs['Base Color'])
        bs.inputs['Specular IOR Level'].default_value=.35
        bs.inputs['Metallic'].default_value=.58
        # Roughness marks sampled from the original metal, not surface decals.
        rough=bs.inputs['Roughness'].links[0].from_node
        wire(calc('ADD',rough.outputs[0],.028),bs.inputs['Roughness'])
    for part in ('right_link17','right_link18'):
        for o,_ in graph.get(part,[]):
            if o.type=='MESH' and len(o.data.materials)and o.data.materials[0]==jaw:finish(o,part)
    if cfg.get('left_finish') in ('A252','A252b'):
        import hashlib
        recipe=json.loads((data/'jaw_left.json').read_text())
        assert recipe['source']=='screwA' and recipe['camera']=='left_wrist'
        for part in ('left_link7','left_link8'):
            file=data/(part+'_finish.png')
            assert hashlib.sha256(file.read_bytes()).hexdigest()==recipe[part+'_hash']
            pieces=[o for o,_ in graph.get(part,[]) if o.type=='MESH' and len(o.data.materials)and o.data.materials[0]==jaw]
            if len(pieces)!=1:raise RuntimeError(('unexpected left jaw',part,len(pieces)))
            finish(pieces[0],part)
    # Two neighbouring rectangular emitters provide grazing reflections.
    light('Wall wash',(710,113,137),(368,-63,26),127000,580,76,(.95,.99,1.))
    light('Work light',(99,-315,152),(364,-56,12),91000,334,65,(1.,.936,.834))
    s.cycles.max_bounces=6;s.cycles.diffuse_bounces=3;s.cycles.glossy_bounces=4
    s.cycles.adaptive_threshold=.028
    s.view_settings.look='AgX - Medium High Contrast'
    # Independent fine grain on the measured tabletop and workshop coating.
    for m in (panel,plate,brass,base,chrome,pale):
        nt=m.node_tree;bs=nt.nodes.get('Principled BSDF')
        bas=bs.inputs['Base Color']
        old=bas.links[0].from_socket if bas.links else None
        mix=nt.nodes.new('ShaderNodeMixRGB');mix.blend_type='MULTIPLY';mix.inputs[0].default_value=.24
        if old:nt.links.new(old,mix.inputs[1])
        else:mix.inputs[1].default_value=bas.default_value
        n=nt.nodes.new('ShaderNodeTexNoise')
        n.inputs['Scale'].default_value=.117;n.inputs['Detail'].default_value=6.;n.inputs['Roughness'].default_value=.71
        nt.links.new(nt.nodes.new('ShaderNodeTexCoord').outputs['Object'],n.inputs['Vector'])
        nt.links.new(n.outputs['Fac'],mix.inputs[2]);nt.links.new(mix.outputs[0],bas)
    if cfg['scene']=='carrier':
        # Recesses and laser legends on the rigid carrier. No new grasp affordance.
        for sign,letter in ((1,'L'),(-1,'R')):
            for x in (-5.1,5.1):
                screw('carrier',transform((x,69*sign+2.9,23.06)),1.46)
            text('carrier',letter,(-1.62,69*sign-3,23.065),3.9,ink)
            screw('carrier',transform((0,44*sign,5.1)),2.26)
        text('carrier','  AX  /  2    ·    6061 T6   ',(2,0,5.07),3.8,etch,-pi/2)
        for k in range(12):
            link(block('Guide mark',(.5,.15,.02),etch),'carrier',transform((-8.,(k-5.5)*4,5.055)))
    if cfg['scene']=='case':
        text('cover','ESD  /  24',(-20,0,2.19),3.8,etch)
        for side in (-1,1):
            link(wheel('Pin visible',1.87,5.2,chrome,.22),'cover',transform((-1,21.5*side,0),(pi/2,0,0)))
        for i in range(-3,4):
            link(block('Cover slots',(.54,6.1,.035),oxide,.03),'cover',transform((-32,i*0+14.,2.11))@transform((i*2.23,0,0)))
    if cfg['scene']=='harness':
        for j in (-1,1):
            for k in (-1,1):screw('plug',transform((j*9,k*6.2,8.94)),1.1)
        for k in range(3):
            link(wheel('Bushing',2.64,.6,poly,.22),'plug',transform((0,-9.6-.85*k,-5.62),(pi/2,0,0)))
    if cfg['scene']=='interlock':
        for j in (-1,1):screw('bench',transform((j*53,0,.13)),1.63)
        text('bench','INTERLOCK',(56.,0,.16),4.4)
    # Increase fine local relief only on the zero-height visual engraved layer.
    for m in (plate,panel):
        bs=m.node_tree.nodes.get('Principled BSDF')
        if 'Anisotropic IOR Level'in bs.inputs:bs.inputs['Anisotropic IOR Level'].default_value=.26
