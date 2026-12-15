"""Alternate rigid wrist mount for Panda. Never add a third view.

Geometry is the fixed-joint chain of ManiSkill's panda_v3 PandaWristCam, re-expressed
on the coincident hand frame of the original Panda rig. Only the imager transform,
intrinsics and clip plane are changed. No camera housing/contact simulation is implied.
"""
import numpy as np
from scipy.spatial.transform import Rotation
from bench.mounted import AXIS,calibration
from bench.robots import numbers
import math
SOURCE='https://github.com/mani-skill/ManiSkill'
MODEL='mani_skill/assets/robots/panda/panda_v3.urdf'
MODEL_BLOB='91f8cdcac2383711cbe8b04759109cac75b8d1d7'
SENSOR='mani_skill/agents/robots/panda/panda_wristcam.py'
SENSOR_BLOB='c4d41c19669b79866f6105285af93e6e29e9ae47'
MOUNT='mani-panda-v3'
NAME='hand_camera'
NATIVE=(128,128)
K=(64.,64.,63.5,63.5)
CLIP_MM=10.
def local():
    # URDF fixed parent-from-child transforms. Positions in metres.
    a=Rotation.from_euler('xyz',[0.,-1.5707,3.1415]).as_matrix()
    translation=np.array([.035,0.,.036])+a@np.array([0.,.020,.0115])
    return translation,a@AXIS
def attach(doc,hand):
    cams=doc.findall('.//camera')
    assert len(cams)==2 and hand=='hand'
    old=doc.find(".//body[@name='hand']/camera[@name='robotwin_wrist']")
    assert old is not None
    # Verify this is the matched fixed hand and jaw pair before replacing the imager.
    _,proof=calibration('panda')
    assert proof['link']==hand and proof['source_link']=='panda_hand'
    # Use the registered fixed transform as the model input. Check it against
    # the source URDF chain before use so a changed mount cannot be concealed.
    position = (0.04649814682549144, -0.020001065430429277, 0.0360011077581396)
    quat = (3.405824262709957e-05, 0.7071395375983911, 0.7070740216168465, 3.405508715483644e-05)
    p, axes = local()
    np.testing.assert_allclose(p, position, rtol=0, atol=2e-16)
    np.testing.assert_allclose(axes, Rotation.from_quat(np.roll(quat, -1)).as_matrix(), rtol=0, atol=2e-15)
    old.attrib.clear()
    old.attrib.update(name=NAME,mode='fixed',pos=numbers(position),
       quat=numbers(quat),
       resolution=numbers(NATIVE),fovy='90')
    assert len(doc.findall('.//camera'))==2
def verify(model):
    assert model.ncam==2 and {model.camera(i).name for i in range(2)}=={'head',NAME}
    c=model.camera(NAME)
    assert model.body(int(c.bodyid.item())).name=='hand'
    hand=model.body('hand')
    np.testing.assert_allclose(hand.pos,[0.,0.,.107],rtol=0,atol=1.e-8)
    actual=Rotation.from_quat(np.roll(hand.quat,-1)).as_matrix()
    np.testing.assert_allclose(actual,Rotation.from_euler('z',-math.pi/4).as_matrix(),rtol=0,atol=8.e-6)
    p,r=local()
    np.testing.assert_allclose(c.pos,p,rtol=0,atol=1.e-10)
    np.testing.assert_allclose(Rotation.from_quat(np.roll(c.quat,-1)).as_matrix(),r,rtol=0,atol=1.e-10)
    assert tuple(model.cam_resolution[c.id])==NATIVE and c.fovy.item()==90.
