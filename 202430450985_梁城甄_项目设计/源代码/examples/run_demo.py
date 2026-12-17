#!/usr/bin/env python3
"""运行示例：仿真 examples/tank.lua（由 main.py 从 examples/tank.mdl 生成）。

使用步骤（在 源代码/ 目录下执行）：
    python main.py examples/tank.mdl -o examples/tank.lua
    python examples/run_demo.py

需要 lupa（pip install -r requirements.txt）在 Python 中执行生成的 Lua 代码。
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LUA_FILE = HERE / "tank.lua"
DT = 0.01


def main():
    if not LUA_FILE.is_file():
        print("找不到 %s，请先执行: python main.py examples/tank.mdl -o examples/tank.lua" % LUA_FILE)
        return 1
    try:
        from lupa import LuaRuntime
    except ImportError:
        print("缺少 lupa，请先执行: pip install -r requirements.txt")
        return 1

    lua = LuaRuntime()
    module = lua.execute(LUA_FILE.read_text(encoding="utf-8"))
    model = module.new(lua.table(dt=DT))  # 可用 dt 覆盖默认步长

    print("  t(s)  setpoint  disturbance    level   control")
    print("------  --------  -----------  -------  --------")
    level = control = 0.0
    for k in range(301):
        t = round(k * DT, 10)
        setpoint = 1.0 if t >= 0.2 else 0.0
        disturbance = 0.3 if t >= 1.2 else 0.0
        y = model.step(model, lua.table(setpoint, disturbance), t)
        level, control = y[1], y[2]
        if k % 25 == 0:
            print("%6.2f  %8.2f  %11.2f  %7.4f  %8.4f"
                  % (t, setpoint, disturbance, level, control))
    print("仿真结束：301 步，最终 level=%.4f，control=%.4f" % (level, control))
    return 0


if __name__ == "__main__":
    sys.exit(main())
