"""Keep the pinned runner unchanged and distinguish alternate RGB in its launch record."""
from engine.visual_profile import stamp
from runner import milli


if __name__ == "__main__":
    revision = stamp()
    if revision:
        milli.VERSION += "+" + revision
    milli.main()
