"""A one-episode bundle can still be passed to legacy tools expecting a raw path."""
from pathlib import Path
import sys

from .common import load, local, require


def episode_path(path):
    path = Path(path)
    if (path/"records"/"plan.json").is_file():
        cases = load(local(path, "records/plan.json"))["cases"]
        require(len(cases) == 1, "choose one episode, using its raw path in episodes.csv")
        return local(path, cases[0]["raw"])
    return path


if __name__ == "__main__":
    print(episode_path(sys.argv[1]))
