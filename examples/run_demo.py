"""Compile examples/tank.mdl into a Lua function file and simulate it.

    python examples/run_demo.py

The generated Lua chunk defines a global function ``tank(t, u1, u2)``;
state lives in file-local variables and dt is inferred from successive t.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from simulink2lua import compile_model  # noqa: E402

MODEL = os.path.join(HERE, "tank.mdl")
LUA_FILE = os.path.join(HERE, "tank.lua")
DT = 0.01


def main():
    lua_source = compile_model(MODEL, func_name="tank")
    with open(LUA_FILE, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(lua_source)
    print("compiled %s -> %s (%d lines)" % (
        os.path.relpath(MODEL, ROOT), os.path.relpath(LUA_FILE, ROOT),
        lua_source.count("\n")))

    try:
        from lupa import LuaRuntime
    except Exception:
        print("lupa is not installed (pip install lupa); run examples/tank.lua with Lua directly")
        return

    lua = LuaRuntime()
    lua.execute(lua_source)
    fn = lua.globals()["tank"]

    print()
    print("  t (s)   setpoint   disturbance   level     control")
    print("  -----   --------   -----------   -------   -------")
    for k in range(301):
        t = round(k * DT, 10)
        setpoint = 1.0 if t >= 0.2 else 0.0
        disturbance = 0.3 if t >= 1.2 else 0.0
        y = fn(t, setpoint, disturbance)
        level, control = y[0][1], y[1][1]
        if k % 25 == 0:
            print("  %5.2f   %8.2f   %11.2f   %7.4f   %7.4f" % (
                t, setpoint, disturbance, level, control))


if __name__ == "__main__":
    main()
