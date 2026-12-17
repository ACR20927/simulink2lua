# simulink2lua

把 Simulink 模型（或其中一个子系统）编译成Lua函数的工具。  
半年前备考期末周的时候我就想干这个了。很不幸我的编译原理只考了七十多分，还是让ds大人来干这个活吧。  

## 使用说明  
我寻思应该没啥要说明的  
使用的时候应该会有报错，比如报`失败:EV Algorithm 1/高转速转矩限制(放在功率限制之前)/Max Motor Trq vs. Spd Curve1(Lookup_n-D): parameter 'Table' = 'mot.trq': unexpected character '.' in 'mot.trq'
simulink`一般意味着你的Lookup_n-D查找表模块里面用了matlab工作空间里面的变量mot.trq，脚本显然是没法读到的，需要你把引用的变量替换成实际数值。  
又比如报错告诉你碰到了一个unknown symbol那就是碰上脚本不认识的模块了，需要

---

## 特性

- **输入格式**：`.slx`（zip + XML 零件）；R2024b 起保存的 `.mdl`（OPC 文本包，内含同一套 XML）；
  以及经典文本格式 `.mdl`（`Model { ... System { ... } }`）。
- **子系统导出**：`-s Controller` 只编译某个子系统（或模型根），其 Inport/Outport 成为函数的输入/输出。
- **展平**：虚拟子系统、Inport/Outport、Goto/From、Scope/Display/Terminator 等汇点全部处理掉，
  只留下真正参与计算的模块。
- **使能子系统（Enabled Subsystem）**：按 Simulink 实测语义编译——Enable 信号 **> 0** 时执行，
  禁用时内部输出与状态保持（held）；首次使能前输出 0；直通 Inport→Outport 同样受使能门控。
- **While Iterator 子系统**：`while` / `do-while` 循环子系统——同一时间步内迭代执行，带状态模块
  每次迭代视为一步；支持 IC 门控、`cond` 非零判定、`MaxIters`（含 `-1` 不限）、`ResetStates`
  （held / reset）、`ShowIterationPort` 迭代序号输出；跳过迭代时输出与状态保持。
- **数据存储与全局变量**：`Data Store Memory`（模型内存储，支持初始值与向量）、`Data Store Read/
  Write`（缺省同一步“写先于读”，读-改-写回环自动切换为读旧值、步末更新）；模型里**没有**对应
  Data Store Memory 的外部全局数据存储（Simulink.Signal / 模型外全局），自动作为生成函数的参数传入：
  `mdl:step(u, t, g)` 的第 3 个参数 `g` 是“存储名 → 值”的 Lua 表，`M.globals` 给出全部名称。
- **Goto/From 可见性**：按 Simulink 语义实现 `local`（默认，仅同一系统）/ `scoped`（向下可见）/
  `global`（全域）；找不到可见标签时输出 0 并给出警告（与 Simulink 默认行为一致）。
- **代数环检测**：按直通（direct-feedthrough）属性拓扑排序，发现环路时报告完整环路路径。
  经过数据存储（Data Store）的反馈环不算代数环：按 Simulink 实测规则断开（见“语义说明”）。
- **报错友好**：不支持的模块会一次性列出“路径 (类型)”；参数表达式错误指明模块、参数名与原因。
- **参数表达式**：支持常见 MATLAB 数值表达式（`2*pi`、`[1 2; 3 4]`、`1e-3`、`sqrt(2)` 等），
  工作区变量可用 `-D Kp=2.5` 注入。
- **自包含输出**：运行时库内联在生成文件中，信号统一为 Lua 数组（标量 = 单元素数组），
  运行时做维度/一致性检查；不依赖任何外部 Lua 模块。
- **纯 Python 实现**：工具本体无第三方依赖（Python ≥ 3.9）；附带 Tk 图形界面（标准库 tkinter），
  并已打包为可直接运行的 Windows 独立程序 `dist/Simulink2Lua.exe`（见[打包构建](#打包构建build)）。

---

## 安装

```bash
pip install -e .            # 可选：安装后可用 `simulink2lua` 命令
# 或者不安装，直接在工作区里：
python -m simulink2lua --help
```

测试对照需要 `lupa`（内嵌 Lua 5.5 的 Python 运行时，仅测试用）：

```bash
pip install lupa
```

---

## 快速开始

### 1. 命令行编译

```bash
# 编译整个模型 → tank.lua
python -m simulink2lua examples/tank.mdl

# 只编译子系统 Controller，指定默认步长
python -m simulink2lua examples/tank.mdl -s Controller -o controller.lua --dt 0.01

# 给参数里的符号赋值；查看展平后的网表；只做检查不写文件
python -m simulink2lua plant.slx -D Kp=2.5 -D Ki=0.1 --print-netlist
python -m simulink2lua plant.slx --check
```

| 选项 | 说明 |
| --- | --- |
| `-o, --output` | 输出的 `.lua` 路径（默认 `<模型名>.lua`） |
| `-s, --subsystem` | 只编译指定子系统，如 `Plant/Controller` 或唯一的块名 |
| `--dt` | 写入生成模块的默认采样步长（默认 `0.01`，运行时仍可在 `new({dt=...})` 覆盖） |
| `-D, --define NAME=VALUE` | 定义参数表达式中出现的 MATLAB 符号（可重复） |
| `--print-netlist` | 只打印展平后的网表（调试路由/端口问题很方便） |
| `--check` | 编译并报告问题，但不写文件 |
| `--gui` | 打开图形界面（可带一个模型路径预先载入） |

### 2. 图形界面（GUI）

```bash
python -m simulink2lua --gui                      # 空白启动
python -m simulink2lua --gui examples/tank.mdl    # 启动并载入模型
python -m simulink2lua.gui examples/tank.mdl      # 等价写法
# pip install -e . 之后也可以直接运行：simulink2lua-gui
```

![图形界面](docs/gui.png)

界面只依赖标准库 `tkinter`，是 `gui_core.run_request` 的一层薄壳：

- 表单：模型文件（浏览 `.mdl`/`.slx`）、子系统（可选）、步长 `dt`、参数定义（可选，如 `Kp=2.5, Ki=0.1`，逗号/分号/换行分隔）、输出文件（选择模型后自动填 `<模型名>.lua`，可另存为）。
- 按钮：**编译并生成 Lua**（写文件 + 预览源码）、**仅检查**（只编译不写文件）、**查看网表**（显示展平后的模块与信号来源）、**复制代码**；快捷键 `Ctrl+Enter` / `F5` 编译。
- 结果预览：下方等宽文本框显示生成的 Lua 或网表，状态栏给出摘要（模块数、有状态模块数、输入/输出数、行数）；出错时弹窗给出完整原因（解析错误、代数环、不支持的模块、参数错误等），编译失败不会留下半截输出文件。

> 说明：`tkinter` 是 python.org 官方 Windows 安装包的默认组件；若使用精简/嵌入式 Python 缺少 Tk，
> 程序会提示改用带 Tk 的解释器或命令行版本（本机可用 `py -3.11 -m simulink2lua --gui`）。

### 3. 在 Lua 中使用生成的模块

```lua
local M = require("tank")          -- examples/tank.lua

local mdl = M.new({ dt = 0.01 })   -- dt、t0 均可省略
local y = mdl:step({ setpoint, disturbance })   -- 采样一步：输出、更新状态、t += dt
-- y[1] 为端口 1 输出（数组），y[2] 为端口 2 输出；标量信号如 { 0.95 }

local y2 = mdl:step({ 1.0, 0.3 }, 1.25)         -- 也可以显式指定时间 t
mdl:reset()                                      -- 状态复位、t 回到 t0
```

- `M.n_inputs / M.n_outputs / M.n_blocks / M.default_dt` 等元信息随模块导出。
- 输入可以传数字（自动包装为单元素数组），未连接的输入端口按 0 处理。
- 模块同时兼容 Lua 5.1–5.4、LuaJIT 以及 lupa。

### 4. Python API

```python
from simulink2lua import compile_model

lua_source = compile_model(
    "examples/tank.mdl",
    subsystem=None,            # 例如 "Controller"：只导出子系统
    env={"Kp": 2.5},           # 参数中符号的取值
    dt=0.01,                   # 写入模块的默认 dt
)
open("tank.lua", "w", encoding="utf-8").write(lua_source)
```

可选的 `subsystem` 不存在或有歧义时，会列出模型中可用的子系统路径。

### 5. 运行示例

```bash
python examples/run_demo.py
```

会重新编译 `examples/tank.mdl`（一个带 PI 控制器子系统 + 一阶被控对象的液位模型），
并用内嵌 Lua 运行 3 秒仿真，打印设定值/扰动/液位/控制量：

```
  t (s)   setpoint   disturbance   level     control
  -----   --------   -----------   -------   -------
   0.00       0.00          0.00    0.0000    0.0000
   0.25       1.00          0.00    0.1332    2.2939
   0.50       1.00          0.00    0.7546    2.3749
   ...
   1.50       1.00          0.30    0.9896    1.0301
   ...
   3.00       1.00          0.30    1.0066    1.2979
```

---

## 打包构建（Build）

`dist/` 里是已经构建好的产物，可直接分发：

| 文件 | 说明 |
| --- | --- |
| `dist/Simulink2Lua.exe` | Windows 独立可执行程序（约 11 MB，PyInstaller one-file，内含 Python 与 Tk），免安装、双击即开图形界面，也可把 `.mdl/.slx` 作为参数传给它预载入 |
| `dist/simulink2lua-1.0.0-py3-none-any.whl` | Python 包（`pip install dist\simulink2lua-1.0.0-py3-none-any.whl`，提供 `simulink2lua` 与 `simulink2lua-gui` 两个命令） |
| `dist/simulink2lua-1.0.0.tar.gz` | 源码分发包（含 `runtime.lua`、测试与示例） |

重新构建（一键运行 `build.bat`，或手动执行）：

```bash
# 1) 独立 exe：必须用带 Tk 的解释器（本机为系统 Python 3.11）
py -3.11 -m pip install pyinstaller
py -3.11 -m PyInstaller --noconfirm --clean Simulink2Lua.spec   # -> dist/Simulink2Lua.exe

# 2) Python 包
python -m pip install build
python -m build                                                 # -> dist/*.whl、*.tar.gz
```

`Simulink2Lua.spec` 固定了打包参数：入口 `simulink2lua_gui.py`、`--onefile --windowed`，
并把 `simulink2lua/runtime.lua` 作为数据文件打进包内（`datas=[('simulink2lua/runtime.lua', 'simulink2lua')]`），
所以 exe 不依赖源码目录。已实测：启动 exe 自动载入模型，按 `F5` 生成 `tank.lua`（19,009 字节，
含 `function Model:step`），关闭窗口退出码 0。

---

## 支持的模块

共 40 余种常用模块（别名如 `.mdl`/`.slx` 中的 `Saturate`、`Signum`、`PID 1dof`、
`DiscretePulseGenerator`、`MultiPortSwitch` 等均已覆盖）：

| 分类 | 模块 |
| --- | --- |
| 源 | `Constant`（名为 `ECCalVar*` 的标定占位常量会被忽略、按 0 编译）、`Ground` `Clock` `DigitalClock` `Step` `Ramp` `Sin`/`Sine Wave` `PulseGenerator` `RandomNumber` |
| 数学/运算 | `Gain`（标量/向量/矩阵）、`Sum`/`Add`、`Product`、`Divide`、`Bias`、`Abs`、`Sign`、`Sqrt`、`UnaryMinus`、`Math`（exp/log/10^u/square/sqrt/pow/hypot/rem/mod/atan2/…）、`Trigonometry`、`Rounding`、`MinMax`、`DotProduct`、`Saturation`、`Saturation Dynamic`（输入顺序 up、u、lo）、`DeadZone`、`RateLimiter` |
| 逻辑/切换 | `RelOp`、`Compare To Constant`（`relop`+`const`，输出 1/0，含 `Compare To Zero`）、`Logic`（AND/OR/NAND/NOR/XOR/NOT）、`CombinatorialLogic`、`Switch`、`MultiportSwitch`、`ManualSwitch` |
| 路由 | `Mux`/`BusCreator`/`Concatenate`、`Demux`/`BusSelector`、`Selector`（对话框索引/索引端口）、`Goto`/`From`、`SignalConversion`/`SignalSpecification`/`DataTypeConversion` 等直通块 |
| 离散 | `UnitDelay`、`Delay`、`DiscreteIntegrator`（前向/后向欧拉、梯形）、`DiscreteTransferFcn`、`DiscreteFilter`、`Discrete Derivative`（`gainval`、`ICPrevScaledInput`、可选输出饱和）、`ZeroOrderHold` |
| 连续 | `Integrator`（带限幅）、`Derivative`、`TransferFcn`、`StateSpace`、`PID Controller`（Parallel 形式，含 `PID 1dof`） |
| 查找表 | `Lookup_n-D`（一维，线性/最近邻，外推 Clip/Linear）、经典 `Lookup` |
| 子系统 | 虚拟子系统（任意层嵌套）、**使能子系统** `Enabled Subsystem`（`EnablePort`，默认 held 语义）、**While Iterator 子系统**（`WhileIterator`：while / do-while、迭代序号端口） |
| 数据存储 | `DataStoreMemory`（初始值、向量）、`DataStoreRead`、`DataStoreWrite`；模型外的全局数据存储作为 `step` 的第 3 个参数 `g` 传入 |
| 汇点（不生成代码） | `Scope` `Display` `ToWorkspace` `Terminator` `GotoTagVisibility` 等 |

未列出的模块（`MATLAB Function`、Stateflow、`S-Function`、`ModelReference`、
触发/动作/For Iterator/复位型子系统等）不会被静默忽略，而是报出明确的不支持信息。

---

## 语义说明（对照 Simulink R2024b 实测）

以下细节均通过与真实 Simulink 输出对比确认，并固化在实现中：

- **采样步长**：所有模块按单一速率 `dt` 步进，模块自带的 `SampleTime` 参数被忽略
  （`ZeroOrderHold` 在基频下等价于直通）。
- **使能子系统（Enabled Subsystem）**：仅当 Enable 信号**严格大于 0** 时执行（实测 0 与负数禁用，
  `1e-9` 使能）；禁用期间内部模块输出与状态全部**保持**（hold），首次使能前输出为 0，再次使能后
  从上次状态继续（累加器示例：禁用时停在 3，重新使能后继续 4、5、6、7）。子系统输出即使
  `Inport → Outport` 直连也会被保持。嵌套使能子系统时需所有 Enable 同时 > 0。
**`ECCalVar*` 常量**：模型里名为 `ECCalVar1`、`ECCalVar2`… 的 `Constant` 块（Value 为 `wz_meca_input` 等 MATLAB 工作区标定变量名）统一忽略，不解析 Value、直接按 0 编译（其它名字的 Constant 遇到未知符号仍报错）。
- **`Compare To Constant`**：按 `relop`（`>`、`>=`、`<`、`<=`、`==`、`~=`）与 `const` 比较，输出为数值 `1.0/0.0`（布尔按双精度处理）；`Compare To Zero` 等价于 `const=0`。
- **`Saturation Dynamic`**：端口顺序实测为 `1=up`（上限）、`2=u`（输入）、`3=lo`（下限），输出 `clamp(u, lo, up)`。
- **`Discrete Derivative`**：`y[k] = (gainval·u[k] − prev) / dt`，`prev` 初值为 `ICPrevScaledInput`，每步更新为 `gainval·u[k]`；`DoSatur=on` 时再按 `OutMin/OutMax` 限幅。
- **数据存储（Data Store）**：模型内 `Data Store Memory` 编译为模块持久状态（复位时回到 `InitialValue`，支持标量/向量）。`DataStoreRead/Write` 按作用域就近解析 `Data Store Memory`（当前系统 → 父系统）；找不到对应 Memory 即视为**模型外全局变量**。Simulink 缺省排序是同一步内写先于读（`fx_misc` 中 `A` 恒定读到写入值 2）；当同一存储存在“读 → … → 写”回环（读-改-写）时自动改为读旧值、在步末状态更新阶段写回（`fx_misc` 中 `B` 依次输出 0,1,2,…）。多个存储相互反馈形成跨存储环时，Simulink 允许仿真而不报代数环：环内按顺序保留第一个存储为写先于读，其余存储改为读上一步旧值、步末写回（`fx_dsloop` 二/三存储环与 Simulink 逐点一致，包括同一模型中不受环影响的存储保持写先于读）。外部全局数据存储作为生成函数参数传入：
  ```lua
  local mdl = M.new({ dt = 0.01, globals = { G1 = 2.0 } })  -- 构造时给初值（可选）
  local y = mdl:step(u, t, { G1 = 2.0, G2 = 0.0 })          -- 第 3 个参数 g：全局表
  -- 写操作原地修改 g（g.G2 变为信号数组）；不传 g 时使用 self.g（默认 {}，读缺失键为 0）
  -- M.globals 列出模型引用的全部外部全局名，如 { "G1", "G2" }
  ```
- **While Iterator 子系统**（`WhileBlockType`、`MaxIters`、`ResetStates`、`ShowIterationPort`）：
  每个时间步内循环执行体内模块，体内带状态模块把**每次迭代**当作一步（`UnitDelay` 输出上一次
  迭代的输入）。`while` 类型先看 `IC`（非零才执行），`do-while` 不看 IC；每次迭代顺序为
  “算输出 → 取 `cond`（非零为真，负数也算真）→ 更新状态”，`cond` 为 0 或迭代达到 `MaxIters`
  时结束（`MaxIters=-1` 不设上限）。IC 为 0 时整步跳过并保持上次输出与状态；`ResetStates=reset`
  在每个时间步开始时把体内状态复位；`ShowIterationPort=on` 时输出迭代序号（从 1 开始，循环结束
  保持最后一次迭代序号，跳过时为 0）。与 Simulink `fx_while` 逐点一致。
- **连续模块**：采用前向欧拉积分（与固定步长 `ode1` 一致）：先按当前状态计算输出，
  再用 `dt` 更新状态。`DiscreteIntegrator` 的三种积分方法、`TransferFcn`（可控标准型）、
  `StateSpace`、`PID Controller`（积分与微分滤波均为前向欧拉）均与 Simulink 逐点一致。
- **`DiscreteTransferFcn` 与 `DiscreteFilter` 的区别**：Simulink R2024b 的
  `Discrete Transfer Fcn`（Direct form II）等效于 `z⁻¹·N(z)/D(z)`，分子抽头读取的是
  *延迟后*的输入（无直通）；而 `Discrete Filter` 为 `b0·u[k] + b1·u[k-1] + …`，有直通。
- **`RateLimiter`**：首个采样步输出直接等于输入（不限制），之后每步变化量被限制在
  `[falling·dt, rising·dt]`。
- **`Derivative`**：首步输出 0；`PID Controller` 的一阶滤波微分首步按 `D·N·(u−0)` 计算。
- **`MultiportSwitch`**：控制量向零截断取整（`fix`，不是四舍五入）；默认
  `One-based contiguous`，默认端口为最后一个数据端口；支持 `Zero-based` 与 `Specify indices`。
- **`ManualSwitch`**：`.slx` 中 `CurrentSetting=0` 选中第 2 个输入、`1` 选中第 1 个输入；
  经典 `Sw` 参数保持 0→第 1 输入、1→第 2 输入。
- **`PulseGenerator`**：输出高电平区间为 `(t − PhaseDelay) mod Period < PulseWidth%·Period`，
  对边界做了浮点容差处理；`Sample based` 模式按采样序号计算。
- **`Goto` 标签可见性**：`TagVisibility` 默认 `local`（仅同一系统内的 From 可见）；
  `scoped` 对子系统后代可见；`global` 在全模型可见。不可见的 From 输出 0 并给出 warning。
- **`DeadZone`**：`x < lower → x − lower`；`lower ≤ x ≤ upper → 0`；`x > upper → x − upper`。
- **`Lookup_n-D`**：仅一维；`InterpMethod` 支持线性/最近邻，`ExtrapMethod` 缺省为 `Linear`，
  设为 `Clip` 时两端截断。
- **信号维度**：不做静态维度推断，信号就是数组；矩阵增益（`Multiplication = Matrix(K*u)`）
  与 `StateSpace` 的矩阵维度在参数解析期校验，运行期遇到长度不匹配会抛出清晰错误。
- **布尔/逻辑与关系运算输出**：统一为数值 `1.0/0.0`。

---

## 验证

`tests/fixtures/` 下的模型由 **MATLAB R2024b + Simulink** 实际生成（脚本见
`tools/make_fixtures.m`）：每个模型同时保存为 `.slx` 和 `.mdl`，以固定步长 `ode1`、
`dt = 0.01` 仿真，记录全部根 Outport 的参考轨迹（`*_ref.csv`）与外部输入（`*_in.csv`）。

`tests/test_reference.py` 用工具编译每个模型、通过 lupa 执行生成的 Lua，与参考轨迹逐点比较
（相对误差阈值 `1e-8`）。当前全部通过：

| 模型 | 覆盖内容 | 最大绝对误差（mdl / slx 相同） |
| --- | --- | --- |
| `fx_arith` | Gain（标量/矩阵）、Sum/Product 符号、Bias、Saturation、Sign、Abs、MinMax、Math、Trigonometry、Rounding、UnaryMinus | 4.7e-12（数值量级 ~377） |
| `fx_sources` | Step、Sine Wave、Ramp、Clock、Constant 向量、Pulse Generator、Digital Clock、Ground | 4.9e-15 |
| `fx_discrete` | UnitDelay 反馈环、DiscreteIntegrator（三种方法）、DiscreteTransferFcn、DiscreteFilter、Delay、ZOH | 1.1e-14 |
| `fx_cont` | TransferFcn（真/假分式）、StateSpace、Integrator（带限幅）、Derivative、PID Controller、RateLimiter | 1.6e-13 |
| `fx_logic` | RelationalOperator、Logic、Switch、MultiportSwitch、ManualSwitch、Selector、1-D Lookup（两种外推）、DeadZone、Mux/Demux、Goto/From、SignalSpecification | 9.9e-14 |
| `fx_ctrl` | 真实控制器+被控对象：嵌套子系统、From 读取父系统 global Goto、Scope 汇点、Mux 多路输出、离散滤波 | 1.0e-14 |
| `fx_subsys` | 两级嵌套子系统、局部 Goto/From、Scope/Terminator 汇点 | 1.0e-14 |
| `fx_enable` | 三个使能子系统共用脉冲 Enable：Gain 输出保持、UnitDelay 累加器状态保持、Inport→Outport 直通线保持 | 0（逐点完全一致） |
| `fx_while` | 三个 While Iterator 子系统：偏置条件+迭代序号端口（MaxIters 10）、IC 脉冲门控+状态保持（MaxIters 2）、do-while cond=0 | 0（逐点完全一致） |
| `fx_misc` | Compare To Constant、Saturation Dynamic（上下限动态限幅）、Discrete Derivative（脉冲 100）、Data Store 写先于读（A）、读-改-写（B） | 0（逐点完全一致） |
| `fx_dsloop` | 跨数据存储反馈环：两存储互环（A↔B）、三存储环（C→D→E→C）、写先于读旁路存储 F | 0（逐点完全一致） |

此外 `tests/test_unit.py` 用手写经典 `.mdl` 覆盖：参数表达式（含 `[1 -2]` 与 `[1 - 2]`
的空格规则、矩阵/转置、错误提示）、`.mdl` 词法/转义、展平与端口映射、子系统范围编译、
`--define`、代数环检测、不支持模块报错、CLI 退出码，以及部分模块的端到端数值断言。

此外 `tests/test_enabled.py` 覆盖使能子系统语义（输出/状态保持与 Simulink 参考轨迹逐点一致、
Enable 严格大于 0 阈值、直通线保持、嵌套使能、Trigger/reset 变体报错、使能子系统作根范围报错）；
`tests/test_while.py` 覆盖 While Iterator 语义（偏置条件与迭代序号、cond=0 每步一次、do-while、
IC=0 跳过并保持、ResetStates、MaxIters=-1、嵌套/根范围/缺 IC/未开迭代端口报错、Trigger 仍报错）；
`tests/test_misc.py` 覆盖 Compare To Constant、Saturation Dynamic、Discrete Derivative、`ECCalVar*` 标定常量忽略，以及数据存储
（写先于读、向量初始值、读-改-写、跨存储反馈环、子系统内可见性、索引访问报错）和外部全局变量
作为 `step` 参数（默认 0、`M.globals`、原地写回、写先于读、外部全局变量互环）；
`tests/test_gui_core.py` 覆盖图形界面背后的请求层（参数文本解析、默认输出路径、
仅检查不写文件、网表模式、子系统选择、各类错误输入），不依赖 tkinter。

运行全部测试（89 个用例）：

```bash
python -m unittest discover -s tests -v
```

开发辅助：`python tools/compare_fixtures.py [fx_xxx ...]` 会打印每个 fixture 逐列的最大误差；
重新生成参考数据需要在装有 Simulink 的 MATLAB 中运行：

```matlab
addpath('tools'); make_fixtures('tests/fixtures');
```

---

## 生成的 Lua 代码结构

```
<生成文件>
├─ 头部注释（来源、规模、用法、求解器说明）
├─ 运行时库 rt（内联自 simulink2lua/runtime.lua）
├─ local function init_state(s)       -- 各模块状态的初值
├─ M.new(params) / Model:reset()      -- dt、t0、状态表
└─ Model:step(u, t)
   ├─ 输出阶段：按直通依赖的拓扑顺序逐个模块计算 v[id] = { 端口1, ... }
   ├─ 状态更新阶段：所有带状态模块的更新（读已算好的输入、写新状态）
   └─ 返回 { 各输出端口数组 }
```

每个模块对应一段带注释的 `do ... end`（`-- [id] 路径 (类型)`），状态保存在
`s[id]`，输出保存在 `v[id][port]`；不使用大量局部变量，因此模块数量不受 Lua
单函数局部变量上限（200）限制。生成结果是确定性的（不含时间戳）。

---

## 已知限制

- **不支持的模块/特性**：`MATLAB Function`、Stateflow、`S-Function`、`ModelReference`、
  触发/动作/For Iterator/复位子系统（`TriggerPort`、`ActionPort`、`ForIterator`、`ResetPort`）、
  多维查表、复数信号、定点/整型语义（全部按双精度浮点计算）、基于矩阵的信号（按列优先展开为一维数组）。
- **数据存储**：不支持 `EnableIndexing=on` 的按元素/区域索引读写（会明确报错）；`DataStoreRead/
  Write` 的 `SampleTime` 忽略（单采样率）；外部全局变量按 Lua 信号数组传递（标量可直接传数字），
  Simulink.Signal 对象的维度/数据类型属性不建模；Data Store Memory 的 `Scope` 不区分，统一按“模型内
  存储 + 未声明名称即外部全局”处理。
- **While Iterator 子系统**：仅支持单层（嵌套 While 会明确报错）；把 While 子系统本身用 `-s`
  选作编译根范围暂不支持（请编译其父模型）；体内带状态模块在每次迭代更新状态，与 Simulink
  “每次迭代视作一步”一致，但体内连续状态（如 Integrator）在 Simulink 中本身受限，导出前请确认。
- **使能子系统**：只支持默认的 `held` 语义（`StatesWhenEnabling` / `OutputWhenDisabled` 为
  `reset` 或存在多个 Enable 端口会明确报错）；禁用时保持的是整个输出向量，状态不冻结时钟；
  把使能子系统本身用 `-s` 选作编译根范围暂不支持（请编译其父模型）。
- **单采样率**：忽略模块 `SampleTime`，所有模块每 `dt` 执行一次；`ZeroOrderHold` 视为直通；
  多速率模型需要自行改造或在目标侧按速率调度。
- **连续部分的精度**：连续模块用前向欧拉，步长过大会有离散化误差甚至失稳——这是与
  Simulink `ode1` 对齐的有意选择，不是高精度求解器。
- **总线**：`BusCreator` 当作 `Mux`、`BusSelector`/`Demux` 按输出端口数等宽拆分；
  不解析总线元素名与嵌套总线。
- **代数环**：直通模块之间的信号环只检测并报错（给出环路路径），不做代数环求解；请插入 `UnitDelay`/`Delay` 打断。经过 Data Store 的反馈环不报错，按上文的读旧值规则断开。
- **参数依赖**：参数中的 MATLAB 工作区变量/函数调用无法离线求值，需要用 `--define` 提供符号；
  不支持的函数会报表达式错误。
- **可选控制端口**：`Integrator`/`DiscreteIntegrator`/`DiscreteFilter`/`PID` 的外部复位、初始状态、
  状态输出等附加端口不参与计算（块上多出的输入端口会被忽略，输出仍只取主输出）；
  导出前请在 Simulink 中关闭这些选项。`PID Controller` 的 `Ideal` 形式与 `PID 2dof` 不支持。
- 生成代码假定被控对象在单线程 Lua 状态机中顺序调用，未做并发/重入保护。

---

## 项目结构

```
simulink2lua/             Python 包
  mdl_parser.py           经典 .mdl 文本格式的词法/语法解析
  slx_parser.py           .slx（zip+XML）与 OPC 文本包 .mdl 解析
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
