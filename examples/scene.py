"""Run from the checkout with python -m examples.scene."""
from milli_sim import Scene


def main():
    scene = Scene.load("scenes/industrial/bearing.json")
    # The reference arm already carries the two coupled expander jaws.
    assert scene.compile()[0].ntendon == 2
    scene.step(10)
    # Save and restore the motion of retained objects when rebuilding.
    original_time = scene.data.time
    extra = scene.add("bearing", position=(0.32, -0.16, 0.08))
    print(extra, scene.data.body(extra + "/bearing").xpos)
    scene.remove(extra)
    assert scene.data.time == original_time
    scene.step(10)
    print("Simulation time", scene.data.time)


if __name__ == "__main__":
    main()
