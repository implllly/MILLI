"""Batch, resumable data collection for MILLI random layouts."""

VERSION = "1"
CONFIG_FORMAT = "milli.collect.config/1"
PLAN_FORMAT = "milli.collect.plan/1"
DATASET_FORMAT = "milli.collect.dataset/1"
TASK_FORMAT = "milli.collect.task/1"
CASE_FORMAT = "milli.collect.case/1"
INDEX_FORMAT = "milli.collect.index/1"
EPISODE_FORMAT = "milli.collect.episode/1"
ERROR_FORMAT = "milli.collect.error/1"

STATUSES = ("completed", "no_layout", "error", "interrupted")
TERMINAL = frozenset(STATUSES)
RETRYABLE = frozenset(("error", "interrupted"))
