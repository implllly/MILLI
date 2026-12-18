"""Register the local environment before LeRobot parses --env.type=milli."""
from . import gym_env  # noqa: F401
from lerobot.scripts.lerobot_eval import main

if __name__ == "__main__":
    main()
