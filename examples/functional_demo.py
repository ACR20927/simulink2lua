"""Use the compiled Lua model as a plain function -- no new / step / dt.

    python examples/functional_demo.py

The tool now compiles the model into a *callable* Lua module: require it and
call it like ``f(u, t)``.  State is kept inside the module automatically, and
the sample step is inferred from the gap between successive ``t`` values, so
you never set a step size -- you just write your own time loop in Lua/Python.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from simulink2lua import compile_model  # noqa: E402

MODEL = os.path.join(HERE, "tank.mdl")


def main():
    lua_source = compile_model(MODEL, dt=0.01)

    try:
        from lupa import LuaRuntime
    except Exception:
        out = os.path.join(HERE, "tank.lua")
        with open(out, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(lua_source)
        print("lupa not installed; wrote %s -- run it with any Lua 5.1+ interpreter" % out)
        return

    lua = LuaRuntime(unpack_returned_tuples=True)
    f = lua.execute(lua_source)          # the module itself is callable

    print("  t(s)  setpoint   level    control")
    print("  ----  --------   -----    -------")
    for k in range(301):                 # you drive time; step = t[k]-t[k-1]
        t = round(k * 0.01, 10)
        setpoint = 1.0 if t >= 0.2 else 0.0
        disturb = 0.3 if t >= 1.2 else 0.0
        y = f(lua.table(setpoint, disturb), t)   # no new/step/dt
        if k % 25 == 0:
            print("  %4.2f   %5.2f    %7.4f  %7.4f" % (
                t, setpoint, float(y[1][1]), float(y[2][1])))

    f.reset()   # optional: rewind to initial states and replay


if __name__ == "__main__":
    main()
