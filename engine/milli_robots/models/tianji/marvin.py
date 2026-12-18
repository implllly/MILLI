"""Optional Gento Robotics Marvin Pro M6-696, gripper edition.

No third-party CAD files are copied into the MILLI distribution. Resolve a
version-pinned vendor archive (or an explicit local copy) for this model only.
"""
from hashlib import sha256
from io import BytesIO
import os
from pathlib import Path
import tempfile
from urllib.request import urlopen
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation

VENDOR = "https://docs.gentorobotics.ai/resources/downloads/"
URL = ("https://drive.usercontent.google.com/download?"
       "id=1rlcqADJXox4tUzgbsh1pEI6_MHaPWtDN&export=download&confirm=t")
DIGEST = "d877cfdfb4020331f0d75ef9d1afb8415682b14e9ef833ba958a599af742b4e7"
FOLDER = "Pro-m6-696-gripper/Pro-m6-696-gripper/"
CAMERAS = {"Head depth_Link": "head", "Link_Left_wrist": "left_wrist",
           "Link_Right_wrist": "right_wrist"}


def archive():
    override = os.environ.get("MILLI_TIANJI_ZIP")
    path = (Path(override).expanduser() if override else
            Path.home()/".cache"/"milli"/("marvin-" + DIGEST[:12] + ".zip"))
    if path.is_file():
        data = path.read_bytes()
    elif override:
        raise FileNotFoundError(path)
    else:
        try:
            with urlopen(URL, timeout=75) as response:
                data = response.read(32 * 1024 * 1024)
        except OSError as e:
            raise RuntimeError("Get the gripper URDF from " + VENDOR +
                               " and set MILLI_TIANJI_ZIP to its absolute filename.") from e
    if sha256(data).hexdigest() != DIGEST:
        raise ValueError("Unknown Tianji archive. Expected SHA256 " + DIGEST)
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
            f.write(data)
        os.replace(f.name, path)
    return ZipFile(BytesIO(data))


def vec(a):
    return np.fromstring(a, sep=" ")


def string(a):
    return " ".join(format(float(n), ".14g") for n in a)


def inertial(body, link):
    """Use arm inertia tensors. Estimate peripheral inertia from the assembly.

    In the CAD export a miniature wrist camera alone weighs >5 kg and some
    small fixtures put their center of mass beyond the part.
    """
    name = link.get("name")
    if name.startswith("Link") and name[4] in "1234567":
        i = link.find("inertial")
        inertia = i.find("inertia").attrib
        vals = [inertia["i"+k] for k in ("xx", "yy", "zz", "xy", "xz", "yz")]
        ET.SubElement(body, "inertial", pos=i.find("origin").get("xyz"),
                      mass=i.find("mass").get("value"), fullinertia=" ".join(vals))
    elif name.startswith("Arm_") and "9_" in name:
        ET.SubElement(body, "inertial", pos="0 -.087 0", mass=".2144",
                      diaginertia=".00058 .00049 .00025")
    elif name.startswith("Arm_"):
        i = link.find("inertial")
        ET.SubElement(body, "inertial", pos=i.find("origin").get("xyz"),
                      mass=".0277", diaginertia=".000025 .000004 .000025")
    elif name.startswith("Link8"):
        ET.SubElement(body, "inertial", pos=".025 0 .025", mass=".088",
                      diaginertia=".00005 .00013 .00012")
    elif name.endswith("wrist"):
        ET.SubElement(body, "inertial", pos="0 .018 0", mass=".036",
                      diaginertia=".000007 .000003 .000007")


def build():
    doc = ET.Element("mujoco", model="MILLI / Marvin Pro")
    ET.SubElement(doc, "compiler", angle="radian", autolimits="true")
    ET.SubElement(doc, "option")
    assets = ET.SubElement(doc, "asset")
    scene = ET.SubElement(doc, "worldbody")
    files = {}
    with archive() as z:
        urdf = ET.fromstring(z.read(FOLDER+"urdf/Pro-m6-696.urdf"))
        links = {e.get("name"): e for e in urdf.findall("link")}

        def visit(parent, name, joint=None):
            if joint is None:
                # Table height 770 mm. X forward and Y left in MILLI.
                body = ET.SubElement(parent, "body", name=name, pos="-.045 0 -.77",
                                     quat=".7071067811865 0 0 .7071067811865")
            else:
                org = joint.find("origin")
                rot = Rotation.from_euler("xyz", vec(org.get("rpy")))
                q = string(np.roll(rot.as_quat(), 1))
                body = ET.SubElement(parent, "body", name=name, pos=org.get("xyz"),
                                     quat=q, gravcomp="1")
                if joint.get("type") in ("revolute", "prismatic"):
                    lim = joint.find("limit")
                    ET.SubElement(body, "joint", name=joint.get("name"),
                                  type="hinge" if joint.get("type") == "revolute" else "slide",
                                  axis=joint.find("axis").get("xyz"),
                                  range=lim.get("lower")+" "+lim.get("upper"))
            link = links[name]
            inertial(body, link)
            if not name.startswith("TCP_"):
                item = link.find("visual/geometry/mesh")
                filename = item.get("filename").rsplit("/", 1)[1]
                key = "mv_"+name.replace(" ", "_")
                raw = z.read(FOLDER+"meshes/"+filename)
                triangles = int.from_bytes(raw[80:84], "little")
                if len(raw) != triangles * 50 + 84:
                    raise ValueError("Expected a binary STL")
                if triangles > 200000 and name != "base_link":
                    raise ValueError("unexpected articulated mesh")
                tint = (".11 .12 .14 1" if name.startswith(("Arm_", "Link8", "Link_"))
                        or name in CAMERAS else ".77 .79 .81 1")
                for start in range(0, triangles, 160000):
                    # Partition the 424,462-face base, with no resampling.
                    part = key if not start else key + "_" + str(start)
                    count = min(160000, triangles - start)
                    files[part+".stl"] = (raw[:80] + count.to_bytes(4, "little") +
                                          raw[84+50*start:84+50*(start+count)])
                    ET.SubElement(assets, "mesh", name=part, file=part+".stl",
                                  inertia="shell", maxhullvert="112")
                    ET.SubElement(body, "geom", mesh=part, type="mesh", group="2",
                                  rgba=tint, mass="0", contype="0", conaffinity="0")
                if name.startswith(("Arm_", "Link")):
                    ET.SubElement(body, "geom", mesh=key, type="mesh", group="3",
                                  mass="0", rgba="0 0 0 0")
            if name in CAMERAS:
                # Housing axes come from CAD. A fixed simulated 18-degree
                # optical wedge at both wrist centers keeps the fingertips in
                # the usable field. This is not a factory camera calibration.
                head = name.startswith("Head")
                R = np.array([[-1., 0., 0.], [0., 0., 1.], [0., 1., 0.]])
                if not head:
                    R = R @ Rotation.from_euler("x", 18., degrees=True).as_matrix()
                ET.SubElement(body, "camera", name=CAMERAS[name], pos="0 -.002 0",
                              xyaxes=string(np.r_[R[:, 0], R[:, 1]]), fovy="55" if head else "77")
            for j in urdf.findall("joint"):
                if j.find("parent").get("link") == name:
                    visit(body, j.find("child").get("link"), j)
        visit(scene, "base_link")
    return doc, files
