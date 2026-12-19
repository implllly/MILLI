"""Everyday contact policy for the installed robot, before scene assembly."""

from pathlib import Path

import numpy as np

from engine.milli_robots.rig import LEFT, RIGHT, add, fmt


def _enable_links(parent, include_jaws):
    for body in parent.findall("body"):
        joint = body.find("joint")
        if (
            not include_jaws
            and joint is not None
            and (joint.get("type") == "slide" or joint.get("class") == "finger")
        ):
            # Keep the original masks on other grippers. The AC finger
            # roots overlap even at the standby gap.
            continue
        for geom in body.findall("geom"):
            side = int(geom.get("contype", "0"))
            if side in (LEFT, RIGHT):
                mask = int(geom.get("conaffinity", "0"))
                geom.set("conaffinity", str(mask | side))
        _enable_links(body, include_jaws)


def _cover_links(root, platform):
    # The imported collision class defaults to a fitted capsule, even
    # with a mesh reference. Retain the supplied transforms and materials.
    if platform not in ("piper", "dual_piper", "l5"):
        return
    profile = "l5" if platform == "l5" else "piper"
    with np.load(Path(__file__).with_name("palm_sections.npz")) as sections:
        names = [name for name in sections if name.startswith(profile + "_")]
        for name in names:
            add(
                root.find("asset"),
                "mesh",
                name="palm_" + name,
                vertex=fmt(sections[name].ravel()),
                inertia="convex",
            )
    for body in root.iter("body"):
        link = body.get("name", "").split("/")[-1]
        if link != "link6" and (platform == "l5" or link not in ("link2", "link3")):
            continue
        geom = body.find(f"geom[@mesh='{link}'][@class='collision']")
        if link != "link6":
            geom.set("type", "mesh")
            continue
        # Sections are in wrist coordinates. One convex hull would bridge
        # the recess behind the rails, catching lids that clear the housing.
        body.remove(geom)
        material = {
            key: geom.attrib[key]
            for key in (
                "contype",
                "conaffinity",
                "condim",
                "friction",
                "solref",
                "solimp",
            )
        }
        for i, name in enumerate(names):
            add(
                body,
                "geom",
                type="mesh",
                mesh="palm_" + name,
                name=f"{body.get('name')}/palm_{i}",
                group="3",
                mass="0",
                **material,
            )


def enable_self_collision(root, platform):
    """Let non-adjacent links collide using MuJoCo's native broad phase.

    MuJoCo already removes welded and direct parent/child pairs. The arm-side
    affinity alone makes fingers collide with non-adjacent links of their arm.
    """
    # On these rigs each sliding finger and its welded guard share the
    # arm bit. Enabling it on both sides admits only the opposing jaw:
    # other links already accept the bit, same-jaw parts are welded.
    include_jaws = platform in ("piper", "dual_piper", "l5", "tianji")
    _cover_links(root, platform)
    _enable_links(root.find("worldbody"), include_jaws)
    if platform == "ac":
        # The finger rack hulls overlap by design. The two tip meshes
        # meet first, so only they form a closing pair on each hand.
        contact = add(root, "contact")
        for side in ("left", "right"):
            first = f"{side}_pad1"
            pad = root.find(f".//geom[@name='{first}']")
            slide, spin, roll = pad.get("friction").split()
            add(
                contact,
                "pair",
                geom1=first,
                geom2=f"{side}_pad2",
                condim=pad.get("condim"),
                solref=pad.get("solref"),
                solimp=pad.get("solimp"),
                friction=f"{slide} {slide} {spin} {roll} {roll}",
            )
    if platform == "tianji":
        # These two wrist bearing hulls intersect throughout joint travel.
        # Keep the separately mounted cameras and all other link pairs active.
        contact = add(root, "contact")
        for side in ("L", "R"):
            add(contact, "exclude", body1=f"Link5_{side}", body2=f"Link7_{side}")
