"""CAN opcode names, read straight from common/ops.h so there is one source of truth.

    import ops
    ops.NAME_BY_VALUE[0x410]   # "OP_SOH_CORE"
    ops.OP_SOH_CORE            # 0x410

Only plain `OP_X = 0x...` entries are read. Entries built with OP_RESP(...) are added by applying
the same +0x100 rule that ops.h uses. If ops.h cannot be found (for example the tools folder was
copied elsewhere) the tables are empty and everything still works with raw opcode numbers.
Standard library only.
"""

import os
import re

OPS_H = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "common", "ops.h")
RESP_OFFSET = 0x100   # OP_RESP(cmd) in ops.h

VALUE_BY_NAME = {}
NAME_BY_VALUE = {}


def _load(path: str = OPS_H) -> None:
    try:
        with open(path, encoding="utf-8") as f:
            text = f.read()
    except OSError:
        return
    # Drop comments so example opcodes written in them are not picked up.
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    for name, value in re.findall(r"\b(OP_[A-Z0-9_]+)\s*=\s*(0[xX][0-9A-Fa-f]+)\s*,", text):
        VALUE_BY_NAME[name] = int(value, 16)
    for name, cmd in re.findall(r"\b(OP_[A-Z0-9_]+)\s*=\s*OP_RESP\(\s*(OP_[A-Z0-9_]+)\s*\)", text):
        if cmd in VALUE_BY_NAME:
            VALUE_BY_NAME[name] = VALUE_BY_NAME[cmd] + RESP_OFFSET
    for name, value in VALUE_BY_NAME.items():
        NAME_BY_VALUE.setdefault(value, name)
    globals().update(VALUE_BY_NAME)


def name_of(op: int) -> str:
    return NAME_BY_VALUE.get(op, f"OP_0x{op:03X}")


_load()
