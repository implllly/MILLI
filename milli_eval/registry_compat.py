"""Read v2 receipts from the previous, physically identical stock catalog.

The v2 fingerprint includes the text of dimensions.py, including discovery.
Allow only this audited transition. Changed rules, task sets, or a changed
robot matrix must still fail the ordinary integrity checks.
"""
from . import protocol_v2

PRE_REGISTRY = "109198b3ad120f6d0136aebfc70c52db1b29ec6ef44f7b9165b701955f38a32f"
STOCK_REGISTRY = "866a30c238fbc5d3100c45bae7b1e585af5457664ceffd7b97367776233fd8a5"


def accepts_rules(value):
    current = protocol_v2.digest()
    return value == current or (value == PRE_REGISTRY and current == STOCK_REGISTRY)
