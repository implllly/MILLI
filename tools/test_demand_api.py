"""Real Cycles regression. Run ./milli python tools/test_demand_api.py."""
import argparse

import numpy as np

from milli_sim import environment


CASES = ("base/01-ac-n00", "base/02-ac-n00")
VIEWS = ("head", "left_wrist", "right_wrist")


def frame_count(env):
    """Read the worker request counter, independent of the delivery log."""
    native = env.unwrapped
    worker = getattr(native, "f", None) or native.eye
    return worker.order


def check_keys(images):
    assert tuple(images) == VIEWS and len(images) == len(VIEWS)
    assert "head" in images and "unknown" not in images
    try:
        images["unknown"]
    except KeyError:
        return
    raise AssertionError("unregistered camera returned an image")


def check_images(images, expected):
    for name in VIEWS:
        image = images[name]
        assert image.dtype == np.uint8 and not image.flags.writeable
        np.testing.assert_array_equal(image, expected[name], err_msg=name)


def check(key, width, threads):
    settings = dict(observation="rgb_proprio", command="joint", horizon=6, stride=2,
                    width=width, samples=1, render_threads=threads)
    with environment(key, **settings) as (case, env):
        from precisionbench.catalog import hold

        first, initial_info = env.reset(seed=case.seed)
        # A moving wrist makes using the pose at read time detectable.
        command = hold(first)
        delta = 0.01 if command[0] < env.action_space.high[0] - 0.1 else -0.01
        actions, expected = [], []
        for tick in range(1, 7):
            action = command.copy()
            action[0] += delta * tick
            actions.append(action)
            step = env.step(action)
            assert not step[2] and step[3] == (tick == 6)
            expected.append(step)
        assert frame_count(env) == 12
        report = env.report()
        assert any(not np.array_equal(first["images"][k], expected[1][0]["images"][k])
                   for k in VIEWS), "motion failed to change the exposure"

    with environment(key, on_demand=True, **settings) as (case, env):
        obs, info = env.reset(seed=case.seed)
        np.testing.assert_equal(info, initial_info)
        np.testing.assert_equal(dict(obs, images=dict(obs["images"])), first)
        assert frame_count(env) == 3
        saved = [obs]
        for tick, (action, reference) in enumerate(zip(actions, expected), 1):
            obs, *outcome = env.step(action)
            saved.append(obs)
            np.testing.assert_equal(outcome, list(reference[1:]))
            assert obs.keys() == reference[0].keys()
            for name in obs.keys() - {"images"}:
                np.testing.assert_equal(obs[name], reference[0][name], err_msg=name)
            check_keys(obs["images"])
            assert frame_count(env) == (3 if tick <= 3 else 6)
            if tick == 3:
                # First read at tick 3 must use tick 2. Repeat through two packets.
                check_images(obs["images"], reference[0]["images"])
                check_images(obs["images"], reference[0]["images"])
                check_images(saved[2]["images"], expected[1][0]["images"])
                assert frame_count(env) == 6
        # A newer scheduled exposure already exists. Tick 5 still owns tick 4.
        check_images(saved[5]["images"], expected[4][0]["images"])
        check_images(saved[4]["images"], expected[3][0]["images"])
        assert frame_count(env) == 9
        np.testing.assert_equal(env.report(), report)

        # Leave the last group unread. It must not leak into another episode.
        reset, info = env.reset(seed=case.seed)
        check_images(reset["images"], first["images"])
        np.testing.assert_equal(info, initial_info)
        try:
            saved[6]["images"]["head"]
        except RuntimeError:
            pass
        else:
            raise AssertionError("an expired observation rendered after reset")
    print(key, "OK: 12 eager / 9 on-demand frames, identical RGB, steps and report",
          flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--width", type=int, default=160)
    parser.add_argument("--render-threads", type=int, default=8)
    parser.add_argument("--case", choices=CASES)
    args = parser.parse_args()
    for key in (args.case,) if args.case else CASES:
        check(key, args.width, args.render_threads)
    try:
        with environment(CASES[0], observation="proprio", on_demand=True) as (case, env):
            env.reset(seed=case.seed)
    except ValueError:
        print("Non-RGB mode rejected", flush=True)
    else:
        raise AssertionError("on-demand accepted a non-RGB profile")


if __name__ == "__main__":
    main()
