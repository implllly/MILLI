"""H122. Versioned RoboTwin wrist assemblies on matching Menagerie wrists.

Select only the named movable camera link in a pinned, checked URDF. Never
use static_camera_list, a world view or the fallback first link. The robot's
camera housing is not reimported as additional collision or inertial bodies.
The unmodified Menagerie variant stays camera-free for these two robots.
"""
from model_paths import model_path
from .robots import Rig,REGISTRY,inventory,Rotation,mj,ET,Path,np,numbers
from . import station,front
import hashlib,threading
from zipfile import ZipFile
from functools import lru_cache
SRC=Path(__file__).resolve().parents[1]/'references/robotwin/bodies.zip'
HF='3dc3b798668feb99ac61cc9086d84cbcc3d79186'
REV='11702113eb0ef07d57222e2de88770d020b925c5'
BLOBS={'env_cfg/task_config/_camera_config.yml':'fc83ec6a4c3ef5b3953b34a87857255843aa8d51',
       'env_cfg/task_config/demo_clean.yml':'52e621390c81d1e0afdd67ae7c605fa54775aa25',
       'envs/robot/robot.py':'6f95f934b69c0e885538bfacb3012b33821907d8',
       'envs/camera/camera.py':'46d960d54a96b1370803e192a5c198a4dde80d66'}
DATA='85ffeff55a5066def5931224a85cfa3f8abaa1fbf779bd17789a7fb3f85bc789'
FILES={
    'piper':('piper/piper','fa27856fc91f085877c4d022790372fe8d38f27000e7bc0c8bd091cc986c02c2',
        'link6',('link6_to_camera_mount','camera_joint'),('joint7','joint8')),
    'panda':('franka-panda/panda','be80276223ca90363197d4316230173815b5ea45b1733ac514eb572ff1db786f',
        'panda_hand',('hand_to_camera_mount','camera_joint'),('panda_finger_joint1','panda_finger_joint2'))}
CAM='robotwin_wrist'
# demo_clean.wrist_camera_type and _camera_config.yml. No head or auxiliary view.
SIZE=(320,240);FOV=37.
# Columns are MuJoCo right, up, back expressed in SAPIEN forward, left, up.
AXIS=np.array([[0,0,-1],[-1,0,0],[0,1,0]],float)
def vec(s):return np.fromstring(s,sep=' ')
def mat(R=np.eye(3),pos=np.zeros(3)):
    z=np.eye(4);z[:3,:3]=R;z[:3,3]=pos
    return z
def T(j):
    origin=j.find('origin')
    return mat(Rotation.from_euler('xyz',vec(origin.get('rpy'))).as_matrix(),vec(origin.get('xyz')))
@lru_cache(maxsize=1)
def verify():
    h=hashlib.sha256()
    with SRC.open('rb')as f:
        for x in iter(lambda:f.read(2**20),b''):h.update(x)
    assert h.hexdigest()==DATA
    return True
@lru_cache(maxsize=2)
def calibration(key):
    """Use the transform extracted by calibrate_from_urdf without fetching the scene archive."""
    import json
    payload = Path(__file__).with_name("wrist_calibration.json").read_bytes()
    if hashlib.sha256(payload).hexdigest() != "c464f3b122b5976874720f98ba8d6a97bda436bc3ab87bd36d8c007478908675":
        raise ValueError("Camera calibration changed")
    meta = json.loads(payload)[key]
    meta.update(chain=FILES[key][3], resolution=SIZE)
    assert meta['urdf_sha256'] == FILES[key][1] and meta['link'] == REGISTRY[key].wrist
    return np.array(meta['mujoco'],dtype=float),meta

def calibrate_from_urdf(key):
    path,sha,body,chain,fingers=FILES[key]
    assert verify()
    fname='embodiments/'+path+'.urdf'
    with ZipFile(SRC)as f:src=f.read(fname)
    assert hashlib.sha256(src).hexdigest()==sha
    doc=ET.fromstring(src)
    joint=lambda n:doc.find(f"./joint[@name='{n}']")
    matrix=np.eye(4);prefix=body
    for j in map(joint,chain):
        assert j.get('type')=='fixed' and j.find('parent').get('link')==prefix
        prefix=j.find('child').get('link')
        matrix=matrix@T(j)
    assert prefix=='camera'
    # Verify parent coordinate systems using the arm flange and both jaws,
    # including reversed coordinates for PiPER's negative right slide.
    from .robots import PATH
    spec=REGISTRY[key]
    model=mj.MjModel.from_xml_path(model_path(PATH/spec.folder/spec.xml))
    assert model.ncam==0
    def parent(n):
        b=model.body(n)
        return mat(Rotation.from_quat(np.roll(b.quat,-1)).as_matrix(),b.pos)
    mount=parent(spec.wrist)
    flange=T(joint('joint6'))if key=='piper'else T(joint('panda_joint8'))@T(joint('panda_hand_joint'))
    np.testing.assert_allclose(flange,mount,rtol=0.,atol=8.e-6)
    for side,(n,srcname)in enumerate(zip(spec.fingers,fingers)):
        jp=joint(srcname)
        assert jp.find('parent').get('link')==body
        finger=parent(n)
        np.testing.assert_allclose(T(jp)[:3,3],finger[:3,3],rtol=0.,atol=2.e-6)
        j=model.body(n).jntadr[0]
        axis=finger[:3,:3]@model.jnt_axis[j]
        sign=-1 if key=='piper'and side==1 else 1
        actual=T(jp)[:3,:3]@vec(jp.find('axis').get('xyz'))
        np.testing.assert_allclose(actual,axis*sign,rtol=0.,atol=1.e-5)
    u=matrix@mat(AXIS)
    np.testing.assert_allclose(-u[:3,2],matrix[:3,0],rtol=0.,atol=1.e-10)
    report=dict(asset=fname,urdf_sha256=sha,archive=DATA,version=HF,repo=REV,blobs=BLOBS,
                link=spec.wrist,source_link=body,chain=chain,sapien=matrix.tolist(),mujoco=u.tolist(),
                type='D435',resolution=SIZE,fovy=FOV,flange_error=float(abs(flange-mount).max()))
    return u,report
class MountedRig(Rig):
    def root(self,dt):
        doc=super().root(dt)
        assert len(doc.findall('.//camera'))==0
        pose,meta=calibration(self.name)
        link=doc.find(f".//body[@name='{self.spec.wrist}']")
        quat=np.roll(Rotation.from_matrix(pose[:3,:3]).as_quat(),1)
        ET.SubElement(link,'camera',name=CAM,pos=numbers(pose[:3,3]),quat=numbers(quat),
                    resolution=numbers(SIZE),fovy=str(FOV),mode='fixed')
        return doc
def make(key,part,start='pick',*,mode='precision',**kw):
    if key=='l5':return front.make(key,part,start,mode=mode,**kw)
    assert key in FILES
    assert threading.current_thread()==threading.main_thread()and station.Rig is Rig
    try:
        station.Rig=MountedRig
        e=station.Station(key,part,start=start,mode=mode,**kw)
    finally:station.Rig=Rig
    m=e.cell.m
    assert m.ncam==1 and m.camera(0).name==CAM
    assert m.body(m.cam_bodyid[0]).name==REGISTRY[key].wrist and m.cam_bodyid[0]>0
    assert tuple(m.cam_resolution[0])==SIZE and m.cam_fovy[0]==FOV
    return e
def check(e,d):
    k=e.arm_name
    m=e.cell.m
    pose,report=calibration(k)
    b=d.body(report['link'])
    world=mat(b.xmat.reshape(3,3),b.xpos)
    expected=world@pose
    v=d.camera(CAM);obs=mat(v.xmat.reshape(3,3),v.xpos)
    err=float(abs(obs-expected).max())
    assert err<1.e-10
    return err
