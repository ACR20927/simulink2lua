# simulink2lua mini

把 Simulink 模型（经典 `.mdl` 文本格式）或其中的一个子系统编译成**自包含的 Lua 模块**：
生成的 `.lua` 文件只用 Lua 内置运算（不需要任何运行时库），按采样步调用即可完成仿真。

## 环境要求

- Python 3.8 及以上（工具本体只用标准库：`argparse`、`dataclasses`、`math` 等）
- `lupa >= 2.0`：仅在运行示例仿真与端到端测试时需要（`pip install -r requirements.txt`）

## 快速开始

在本目录（`源代码/`）下执行：

```bash
# 1. 编译整个模型，输出 examples/tank.lua
python main.py examples/tank.mdl -o examples/tank.lua

# 2. 只编译子系统 Controller（输入/输出端口变为函数的输入/输出）
python main.py examples/tank.mdl -s Controller -o examples/controller.lua

# 3. 指定默认步长
python main.py examples/tank.mdl --dt 0.01

# 4. 运行示例仿真（需要 lupa），打印液位控制结果
python main.py examples/tank.mdl -o examples/tank.lua
python examples/run_demo.py

# 5. 运行全部测试（23 个用例）
python -m unittest discover -s tests -v
```

`python main.py --help` 可查看全部参数。

## 生成的 Lua 模块

```lua
local M = dofile("examples/tank.lua")
local mdl = M.new({ dt = 0.01 })      -- dt / t0 均可省略
local y = mdl:step({ 1.0, 0.3 })      -- 采样一步（t 自动按 dt 累加），返回 { level, control }
local y2 = mdl:step({ 1.0 }, 1.25)    -- 也可显式指定时间 t
mdl:reset()                           -- 状态与时间复位
```

模块同时导出 `M.default_dt`、`M.n_inputs`、`M.n_outputs`、`M.n_blocks`、`M.n_stateful`。
信号均为标量数值；连续块 `Integrator` 使用前向欧拉积分：`s = s + dt * u`。

## 输入格式与支持的模块

输入为经典 Simulink `.mdl` 文本模型（`Model { System { Block { ... } Line { ... } } }`），
支持子系统嵌套、`Branch` 分支连线。

| 类别 | 模块 |
| --- | --- |
| 边界 / 结构 | `Inport`、`Outport`、`SubSystem`（虚拟子系统，编译时展平） |
| 信号源 | `Constant`（Value）、`Step`（Time / Before / After） |
| 运算 | `Gain`、`Sum`（Inputs 如 `"+-"`）、`Product`、`Saturation`（UpperLimit / LowerLimit） |
| 状态 | `UnitDelay`（InitialCondition）、`Integrator`（InitialCondition，前向欧拉） |

不支持的模块类型、参数非数值、连线引用不存在的模块、子系统重名等问题都会给出中文错误信息并返回非 0 退出码。

## 目录结构

```
源代码/
├── main.py                 命令行入口
├── mdl_parser.py           .mdl 文本词法/语法分析 -> Node 树
├── compiler.py             建模、展平、拓扑排序/代数环检测、Lua 代码生成
├── requirements.txt        说明：工具本体无第三方依赖；lupa 用于示例与测试
├── examples/
│   ├── tank.mdl            液位控制示例模型（含 Controller 子系统）
│   ├── tank.lua            示例：main.py 生成的 Lua 模块
│   ├── controller.lua      示例：只编译 Controller 子系统的输出
│   └── run_demo.py         示例仿真脚本（通过 lupa 执行生成的 Lua）
└── tests/
    ├── test_compiler.py    23 个测试用例（解析/展平/排序/代数环/Lua 端到端/CLI）
    └── tdd_logs/           TDD 过程真实运行记录：red.txt / green.txt / refactor.txt
```
