"""Finger body sets for release and incidental contact checks."""


def finger_bodies(model, arms, *, guards_only=False):
    """Include rigid shells welded to a finger, but never use them as grasp evidence."""
    pads = {body for arm in arms for body in arm.pads}
    return frozenset(
        body
        for body, parent in enumerate(model.body_weldid)
        if parent in pads and (not guards_only or body != parent)
    )
