# simulink2lua

把 Simulink 模型（或其中一个子系统）编译成Lua函数的工具。  
半年前备考期末周的时候我就想干这个了。很不幸我的编译原理只考了七十多分，还是让ds大人来干这个活吧。  
这个也是我的期末课设。  

## 使用说明  
如图，我寻思应该没啥要说明的。  
  <img width="1041" height="804" alt="image" src="https://github.com/user-attachments/assets/76f93c53-fac7-4d42-8816-3814eff65cd7" />

使用的时候大概率会有报错，比如报
```
失败:EV Algorithm 1/高转速转矩限制(放在功率限制之前)/Max Motor Trq vs. Spd Curve1(Lookup_n-D):
 parameter 'Table' = 'mot.trq': unexpected character '.' in'mot.trq'simulink
```
一般意味着你的Lookup_n-D查找表模块里面用了matlab工作空间里面的变量mot.trq，脚本显然是没法读到的，需要你把引用的变量替换成实际数值。  
又比如报错告诉你碰到了一个unknown symbol那就是碰上脚本不认识的模块了，需要让ai把这个模块的翻译规则写到blocks.py里面。你可以告诉我，或者自己解决它。  


### 编译出来的函数怎么用（函数式，推荐）

编译后 `require` 一下就是个能直接调用的函数，**不用 new、不用设步长、不用 reset**，时间循环自己写：

```lua
local f = require('tank')          -- 生成文件去掉 .lua；同目录才找得到
for k = 0, 300 do
  local t = k * 0.01               -- 你自己控制时间，步长 = 相邻两次 t 之差
  local y = f({setpoint, disturb}, t)
  local level, control = y[1][1], y[2][1]   -- 输出是数组，标量取 [1]
end
f.reset()                          -- 想从头再跑就调它（可选）
```
状态（积分器/延迟/数据存储记住的上一次的值）藏在 `f` 内部自动递推，所以**每个时间步都要调一次**，别跳步。传入的 `t` 相邻两次的差就是本步 `dt`；第一次用编译默认值。有外部全局变量的模型签名是 `f(u, t, g)`，`g` 是「变量名→值」的表。

旧的面向对象用法仍然可用：`local mdl = M.new({dt=0.01}); mdl:step(u, t); mdl:reset()`。两者状态独立、互不影响。可运行示例：`python examples/functional_demo.py`。

### 平铺函数模式（--flat，要具名参数 f(p1,...,pN) 用这个）

GUI 里「输出风格」默认就是**平铺函数**，函数名栏留空则取子系统名；想用旧的 `f(u,t,g)` 就在下拉框切到「模块」。命令行加 `--flat` 同理：

加 `--flat` 时编译器直接产出一个**具名参数的普通函数**,而不是 `f(u,t)`：

```bash
python -m simulink2lua model.slx -s "EV Algorithm 1" --flat --func-name EV_Algorithm_1 -o ev.lua
```

```lua
local M = require('ev')            -- 返回模块表，同时全局函数名是 EV_Algorithm_1
M.set_globals{ m = 1500, Efficiency = 0.9, ... }   -- 外部全局变量，可选
local torque = EV_Algorithm_1(accCmd, spdLF, spdRF, spdLR, spdRR,
                              steerDeg, vehSpd, brkPrs, ay)  -- 参数名 = Inport 名
M.reset()                          -- 状态/时间归零
M.set_dt(0.01)                     -- 改连续模块的步长
```

**状态量放在函数外面**：生成文件用模块级 local（`s` 块状态、`held` 使能保持、`g` 外部全局、`v` 信号、`t` 时间、`dt` 步长）保存所有需要保留的量，函数本身每调用一次推进一拍。函数名省略 `--func-name` 时取子系统名（非法字符换成 `_`）。单输出端口返回标量/向量本身，多输出端口返回多个值。


## 项目结构

```
simulink2lua/             Python 包
  mdl_parser.py           经典 .mdl 文本格式的词法/语法解析
  slx_parser.py           .slx 与 OPC 文本包 .mdl 解析
  model.py                Block/Line/System IR、端口推断、加载入口
  netlist.py              展平、From/Goto 解析、子系统作用域
  matlab_expr.py          MATLAB 数值表达式/矩阵字面量求值
  blocks.py               模块语义库（每类模块一个翻译函数）
  runtime.lua             内联到生成文件中的 Lua 运行时
  codegen.py              拓扑排序、代数环检测、Lua 代码拼装
  cli.py / __main__.py    命令行入口（--gui 启动界面）
  gui.py                  Tk 图形界面
  gui_core.py             界面无关的请求逻辑（编译/检查/网表）
  errors.py               异常类型
simulink2lua_gui.py       桌面入口（PyInstaller 打包入口）
Simulink2Lua.spec         PyInstaller 打包配置
build.bat                 一键构建 exe + wheel + sdist
dist/                     构建产物（Simulink2Lua.exe、*.whl、*.tar.gz）
tests/
  test_unit.py            单元测试（不依赖 Simulink/MATLAB）
  test_reference.py       与 Simulink 参考轨迹的对比测试
  test_enabled.py         使能子系统语义测试
  test_while.py           While Iterator 子系统语义测试
  test_misc.py            新模块与数据存储/外部全局变量测试
  test_gui_core.py        图形界面请求层测试
  fixtures/fx_*           真实 Simulink 模型（.mdl/.slx）及参考数据
examples/
  tank.mdl                示例模型（PI 控制器子系统 + 一阶对象）
  tank.lua                整个模型编译结果
  tank_controller.lua     只编译 Controller 子系统的结果
  run_demo.py             编译 + 仿真演示
tools/
  make_fixtures.m         MATLAB 脚本：生成 fixture 模型与参考数据
  compare_fixtures.py     开发用逐列误差对比脚本
docs/
  gui.png                 图形界面截图
pyproject.toml
```
