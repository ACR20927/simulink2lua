"""Shared helpers for calling the generated pure-function Lua files.

Generated chunks define a single global function and keep their state in
file-local variables; they no longer return a module table.  These helpers
load the chunk, find that function, and normalise its return values into a
list of output-port arrays.
"""
import re

try:
    from lupa import LuaRuntime
    HAVE_LUA = True
except Exception:  # pragma: no cover
    HAVE_LUA = False

NL = chr(10)

# The generated file keeps `_last_t` file-local.  For numerical comparisons
# against fixed-step Simulink runs we need to pretend a previous call happened;
# a test-only setter is injected into the chunk (it never touches the shipped
# generator).
_SEED = NL + "_G.__seed_last_t = function(v) _last_t = v end" + NL


def function_name(src):
    m = re.search(r"^function\s+([A-Za-z_]\w*)\s*\(", src, re.M)
    if not m:
        raise AssertionError("no global function found in generated Lua")
    return m.group(1)


def load(src, unpack_returned_tuples=True, seed_t=None):
    lua = LuaRuntime(unpack_returned_tuples=unpack_returned_tuples)
    if seed_t is not None:
        src = src + _SEED
    lua.execute(src)
    fn = lua.globals()[function_name(src)]
    if seed_t is not None:
        lua.globals()["__seed_last_t"](seed_t)
    return lua, fn


def ports(y):
    """Normalise the function's return value(s) into a list of port arrays."""
    if isinstance(y, tuple):
        items = y
    else:
        items = (y,)
    return [[float(arr[j]) for j in range(1, len(arr) + 1)] for arr in items]


def vals(y):
    """Flatten all output ports into a single list of floats."""
    return [v for port in ports(y) for v in port]
