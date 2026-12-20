"""Editable MuJoCo scenes. Positions are metres, quaternions are wxyz."""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .catalog import ROOT, catalog


@dataclass(frozen=True)
class Instance:
    asset: str
    name: str
    position: tuple
    quat: tuple
    fixed: bool
    initial: tuple = ()
    controls: tuple = ()


def _vector(value, n):
    v = np.asarray(value, dtype=float)
    if v.shape != (n,) or not np.isfinite(v).all():
        raise ValueError(f"Expected {n} finite coordinates")
    return tuple(v.tolist())


def _settings(timestep, options):
    attrs = dict(options)
    flags = attrs.pop("flag", {})
    node = ET.Element("option", timestep=str(timestep), **attrs)
    if flags:
        ET.SubElement(node, "flag", **flags)
    return node


def _initialize(model, data, items):
    for item in items.values():
        prefix = item.name + "/"
        for name, value in item.initial:
            q = data.joint(prefix + name).qpos
            q[:] = _vector(value, len(q))
        for name, value in item.controls:
            data.ctrl[model.actuator(prefix + name).id] = value


def _source(asset, fixed):
    root = asset.tree()
    # The scene owns solver, viewer and memory settings. Each model.xml also
    # carries its native settings for standalone use.
    for node in list(root):
        if node.tag in ("option", "visual", "size", "statistic"):
            root.remove(node)
    compiler = root.find("compiler")
    base = asset.path.parent
    paths = {} if compiler is None else compiler.attrib
    for node in root.findall("asset/*[@file]"):
        kind = "texturedir" if node.tag == "texture" else "meshdir"
        directory = paths.get("assetdir", paths.get(kind, "."))
        path = (base / directory / node.get("file")).resolve()
        node.set("file", path.as_posix())
    for field in ("assetdir", "meshdir", "texturedir"):
        paths.pop(field, None)
    if fixed:
        for body in root.findall("worldbody/body"):
            for joint in list(body):
                if joint.tag == "freejoint" or (joint.tag == "joint" and joint.get("type") == "free"):
                    body.remove(joint)
    return root


def _child(asset, fixed):
    root = _source(asset, fixed)
    spec = mj.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
    # Names, not numeric indices, survive removing an earlier instance.
    for elements in (spec.joints, spec.actuators, spec.equalities, spec.bodies):
        for i, element in enumerate(elements):
            if not element.name:
                element.name = f"_local_{i}"
    return spec


def _transfer(old, new):
    new.time = old.time
    for i in range(old.model.njnt):
        joint = old.joint(i)
        try:
            target = new.joint(joint.name)
        except KeyError:
            continue
        for attr in ("qpos", "qvel", "qacc_warmstart", "qfrc_applied"):
            getattr(target, attr)[:] = getattr(joint, attr)
    for i in range(old.model.nu):
        try:
            j = new.model.actuator(old.model.actuator(i).name).id
        except KeyError:
            continue
        new.ctrl[j] = old.ctrl[i]
        count = old.model.actuator_actnum[i]
        if count:
            a, b = old.model.actuator_actadr[i], new.model.actuator_actadr[j]
            new.act[b:b+count] = old.act[a:a+count]
    for i in range(1, old.model.nbody):
        try:
            j = new.model.body(old.model.body(i).name).id
        except KeyError:
            continue
        new.xfrc_applied[j] = old.xfrc_applied[i]
        a, b = old.model.body_mocapid[i], new.model.body_mocapid[j]
        if a >= 0 and b >= 0:
            new.mocap_pos[b], new.mocap_quat[b] = old.mocap_pos[a], old.mocap_quat[a]
    for i in range(old.model.neq):
        try:
            j = new.model.equality(old.model.equality(i).name).id
        except KeyError:
            continue
        new.eq_active[j] = old.eq_active[i]


class Scene:
    """Build lazily. After compile(), edits between steps rebuild atomically.

    Reacquire model, data and native handles after each successful edit.
    """
    def __init__(self, *, directory=ROOT, timestep=0.0001, option=None):
        if not math.isfinite(timestep) or timestep <= 0:
            raise ValueError("timestep must be positive and finite")
        self.assets = catalog(directory)
        self.timestep = float(timestep)
        self.option = dict(integrator="implicitfast", cone="elliptic", iterations="65") if option is None else dict(option)
        self.tasks = ()
        self._template = None
        self._mount = None
        self._physics = None
        self._items = {}
        self.spec = self.model = self.data = None

    @property
    def instances(self):
        return tuple(self._items.values())

    def add(self, asset, *, name=None, position=(0, 0, 0), quat=(1, 0, 0, 0), fixed=False,
            initial=None, controls=None):
        if asset not in self.assets:
            raise KeyError(f"Unknown asset {asset!r}")
        if name is None:
            name = asset
            index = 1
            while name in self._items:
                index += 1
                name = f"{asset}_{index}"
        if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]*", name) or name in self._items:
            raise ValueError(f"Invalid or duplicate instance name {name!r}")
        q = _vector(quat, 4)
        if not math.isclose(math.hypot(*q), 1, abs_tol=1e-6) or type(fixed) is not bool:
            raise ValueError("Expected unit quaternion (wxyz) and boolean fixed")
        starts = tuple((key, tuple(values)) for key, values in (initial or {}).items())
        targets = tuple((key, float(value)) for key, value in (controls or {}).items())
        if not all(math.isfinite(value) for _, value in targets):
            raise ValueError("non-finite actuator target")
        item = Instance(asset, name, _vector(position, 3), q, fixed, starts, targets)
        self._replace({**self._items, name: item})
        return name

    def remove(self, name):
        items = self._items.copy()
        del items[name]
        self._replace(items)

    def _replace(self, items):
        if self.model is not None:
            self._build(items)
        self._items = items

    def _build(self, items):
        root = ET.Element("mujoco")
        root.append(_settings(self.timestep, self.option))
        spec = mj.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
        spec.copy_during_attach = True
        for item in items.values():
            child = _child(self.assets[item.asset], item.fixed)
            frame = spec.worldbody.add_frame(pos=item.position, quat=item.quat)
            spec.attach(child, prefix=item.name + "/", frame=frame)
        model = spec.compile()
        data = mj.MjData(model)
        _initialize(model, data, items)
        if self.data is not None:
            _transfer(self.data, data)
        mj.mj_forward(model, data)
        from .scene_physics import bind
        self._physics = bind(model, items)
        self.spec, self.model, self.data = spec, model, data

    def compile(self):
        if self.model is None:
            self._build(self._items)
        return self.model, self.data

    @property
    def has_external_forces(self):
        self.compile()
        return self._physics is not None

    def step(self, nstep=1):
        model, data = self.compile()
        if self._physics is None:
            mj.mj_step(model, data, nstep=nstep)
        else:
            self._physics.step(model, data, nstep)
        return data

    def _signature(self):
        return (self.timestep, json.dumps(self.option, sort_keys=True), self.tasks, self.instances)

    def _layout(self):
        rows = []
        for item in self.instances:
            row = asdict(item)
            for field in ("initial", "controls"):
                values = row.pop(field)
                if values:
                    row[field] = dict(values)
            rows.append(row)
        layout = dict(version=1, timestep=self.timestep, option=self.option,
                      tasks=self.tasks, instances=rows)
        if rows and self._mount is not None and self.instances[0] == self._mount:
            mount = rows.pop(0)
            for attr in ("position", "quat", "fixed"):
                mount.pop(attr)
            layout["mount"] = mount
        return layout

    def open_task(self, task_id=None, *, robot="ac", **settings):
        """Run the calibrated task for this template with its native sampler and scoring."""
        from .task_scene import open_task
        if not self.tasks or self._template is None:
            raise ValueError("a registered layout is required")
        if self._signature() != self._template:
            raise ValueError("edited layouts cannot be scored as registered tasks")
        task_id = self.tasks[0] if task_id is None else task_id
        if task_id not in self.tasks:
            raise ValueError(f"expected one of {self.tasks}")
        return open_task(task_id=task_id, robot=robot, **settings)

    def save(self, path):
        """Save the editable layout, not a checkpoint of the running dynamics."""
        obj = self._layout()
        if self._template != self._signature():
            obj["tasks"] = ()
        Path(path).write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n", encoding="utf8")

    @classmethod
    def load(cls, path, *, directory=ROOT, mounted=True):
        obj = json.loads(Path(path).read_bytes())
        if obj["version"] != 1:
            raise ValueError("Unsupported layout version")
        scene = cls(directory=directory, timestep=obj["timestep"], option=obj.get("option"))
        scene.tasks = tuple(obj.get("tasks", ()))
        if mounted and "mount" in obj:
            scene.add(**obj["mount"])
            scene._mount = scene.instances[0]
        for row in obj["instances"]:
            scene.add(**row)
        if scene.tasks and mounted and Path(directory).resolve() == ROOT:
            # The evaluator samples a fresh layout, so only an unchanged
            # registered template may select it. Also check in-place file edits.
            root = ROOT.parent / "scenes"
            inventory = json.loads((ROOT.parent / "runner/inventory.json").read_bytes())
            path = Path(path).resolve()
            candidates = [path] if path.parent.parent == root else root.glob("*/*.json")
            for template in candidates:
                raw = template.read_bytes()
                key = "../" + template.relative_to(ROOT.parent).as_posix()
                if inventory.get(key) == hashlib.sha256(raw).hexdigest() and json.loads(raw) == obj:
                    scene._template = scene._signature()
                    break
        return scene

    def export_mjcf(self, path):
        """Write a portable layout, with external resources beside the XML."""
        self.compile()
        path = Path(path).resolve()
        resources = path.stem + "_files"
        if path.exists() or (path.parent / resources).exists():
            raise FileExistsError(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        # The native XML serializer rounds tiny inertias. Attach the original
        # source trees instead, so exported contacts retain their precision.
        root = ET.Element("mujoco", model=path.stem)
        ET.SubElement(root, "compiler", angle="radian")
        root.append(_settings(self.timestep, self.option))
        assets = ET.SubElement(root, "asset")
        world = ET.SubElement(root, "worldbody")
        with TemporaryDirectory(dir=path.parent) as tmp:
            folder = Path(tmp)
            files = folder / resources
            copied = {}
            models = {}
            for item in self.instances:
                key = (item.asset, item.fixed)
                if key not in models:
                    files.mkdir(exist_ok=True)
                    tag = f"part{len(models)}"
                    models[key] = tag
                    child = _source(self.assets[item.asset], item.fixed)
                    for node in child.findall("asset/*[@file]"):
                        source = Path(node.get("file"))
                        if source not in copied:
                            target = f"{len(copied)}/{source.name}"
                            (files / target).parent.mkdir()
                            shutil.copyfile(source, files / target)
                            copied[source] = target
                        node.set("file", copied[source])
                    filename = tag + ".xml"
                    ET.ElementTree(child).write(files / filename, encoding="utf-8")
                    ET.SubElement(assets, "model", name=tag, file=f"{resources}/{filename}")
                frame = ET.SubElement(world, "frame", pos=" ".join(map(str, item.position)),
                                      quat=" ".join(map(str, item.quat)))
                ET.SubElement(frame, "attach", model=models[key], prefix=item.name + "/")
            if any(i.initial or i.controls for i in self.instances):
                start = mj.MjData(self.model)
                _initialize(self.model, start, self._items)
                ET.SubElement(ET.SubElement(root, "keyframe"), "key", name="initial",
                              qpos=" ".join(map(str, start.qpos)), ctrl=" ".join(map(str, start.ctrl)))
            ET.indent(root)
            output = folder / path.name
            ET.ElementTree(root).write(output, encoding="utf-8")
            mj.MjModel.from_xml_path(str(output))
            if models:
                files.rename(path.parent / resources)
            output.rename(path)
        return path
