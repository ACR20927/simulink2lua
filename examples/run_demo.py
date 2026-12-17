"""Compile examples/tank.mdl into Lua and simulate it.

    python examples/run_demo.py

The simulation runs inside Python through ``lupa`` (a Lua runtime for Python).
If lupa is not installed the compiled module is still (re)generated and the
script prints the path so you can run it with any Lua 5.1+ interpreter.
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
    # 1) compile the Simulink model (re)generating examples/tank.lua
    lua_source = compile_model(MODEL, dt=DT)
    with open(LUA_FILE, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(lua_source)
    print("compiled %s -> %s (%d lines)" % (
        os.path.relpath(MODEL, ROOT), os.path.relpath(LUA_FILE, ROOT),
        lua_source.count("\n")))

    # 2) simulate with the embedded Lua runtime
    try:
        from lupa import LuaRuntime
    except Exception:
        print("lupa is not installed (pip install lupa); run examples/tank.lua with Lua directly")
        return

    lua = LuaRuntime()
    module = lua.execute(lua_source)
    mdl = module.new(lua.table(dt=DT))

    print()
    print("  t (s)   setpoint   disturbance   level     control")
    print("  -----   --------   -----------   -------   -------")
    for k in range(301):
        t = round(k * DT, 10)
        setpoint = 1.0 if t >= 0.2 else 0.0
        disturbance = 0.3 if t >= 1.2 else 0.0
        y = mdl.step(mdl, lua.table(setpoint, disturbance), t)
        level, control = y[1][1], y[2][1]
        if k % 25 == 0:
            print("  %5.2f   %8.2f   %11.2f   %7.4f   %7.4f" % (
                t, setpoint, disturbance, level, control))


if __name__ == "__main__":
    main()
