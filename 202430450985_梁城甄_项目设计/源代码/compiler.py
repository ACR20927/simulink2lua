"""把 Simulink 模型（经典文本 .mdl）编译成自包含的 Lua 模块。

处理流程::

    build_system(text)      解析文本 -> System / Block / Line 模型树
    flatten_model(system)   展平虚拟子系统 -> 只含叶子模块的 FlatModel 网表
    topo_order(flat)        按"直通依赖"做拓扑排序，检测代数环
    compile_model(...)      逐块翻译并拼装成纯 Lua 代码

约定：
    * 信号只有标量数值（Lua number），生成代码不依赖任何运行时库；
    * 状态块（UnitDelay、Integrator）的输出只依赖历史状态，用于打断反馈环；
    * 连续块 Integrator 采用前向欧拉：s <- s + dt * u。
"""
import heapq
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from mdl_parser import Node, ParseError, parse_mdl

__all__ = [
    "CompileError", "AlgebraicLoopError", "Block", "Line", "System",
    "FlatBlock", "FlatModel", "build_system", "flatten_model", "topo_order",
    "compile_model",
]

#: 状态块：输出取自状态 s[id]，其状态在每个采样步的"更新阶段"修改。
STATE_BLOCKS = ("UnitDelay", "Integrator")


class CompileError(Exception):
    """模型语义或参数错误，消息面向使用者。"""


class AlgebraicLoopError(CompileError):
    """直通模块形成代数环。"""


# ---------------------------------------------------------------------------
# 模型树
# ---------------------------------------------------------------------------

@dataclass
class Block:
    name: str
    btype: str
    params: dict
    path: str
    system: Optional["System"] = None


@dataclass
class Line:
    src: str
    src_port: int
    dst: str
    dst_port: int


@dataclass
class System:
    name: str
    path: str
    blocks: Dict[str, Block] = field(default_factory=dict)
    lines: List[Line] = field(default_factory=list)


@dataclass
class FlatBlock:
    id: int
    path: str
    btype: str
    params: dict
    inputs: List[Optional[tuple]]  # None | ("in", k) | ("blk", id, port0)


@dataclass
class FlatModel:
    scope: str
    blocks: List[FlatBlock]
    n_inputs: int
    outputs: List[Optional[tuple]]


def _int(value, default=1):
    if isinstance(value, (int, float)):
        return int(round(value))
    try:
        return int(str(value).strip())
    except (TypeError, ValueError):
        return default


def _port_number(block):
    return max(_int(block.params.get("Port"), 1), 1)


# ---------------------------------------------------------------------------
# 第一步：解析文本 -> 模型树
# ---------------------------------------------------------------------------

def build_system(text):
    """解析 .mdl 文本并构建 System / Block / Line 模型树。"""
    try:
        root = parse_mdl(text)
    except ParseError as exc:
        raise CompileError("模型语法错误：%s" % exc) from exc
    sys_node = root.get("System")
    if not isinstance(sys_node, Node):
        raise CompileError("模型缺少 System 段")
    name = str(root.get("Name") or sys_node.get("Name") or "model")
    return _system_from_node(sys_node, "", name)


def _system_from_node(node, parent_path, default_name):
    system = System(name=str(node.get("Name") or default_name), path=parent_path)
    where = parent_path or "<根系统>"
    for bnode in node.all("Block"):
        if not isinstance(bnode, Node):
            continue
        block = _block_from_node(bnode, parent_path)
        if block.name in system.blocks:
            raise CompileError("系统 %s 中模块名重复：%s" % (where, block.name))
        system.blocks[block.name] = block
    for lnode in node.all("Line"):
        if isinstance(lnode, Node):
            system.lines.extend(_lines_from_node(lnode))
    return system


def _block_from_node(bnode, parent_path):
    btype = str(bnode.get("BlockType") or "").strip()
    if not btype:
        raise CompileError("模块缺少 BlockType 字段")
    raw_name = bnode.get("Name")
    if raw_name is None or str(raw_name) == "":
        raise CompileError("模块缺少 Name 字段（类型 %s）" % btype)
    name = str(raw_name)
    path = ("%s/%s" % (parent_path, name)) if parent_path else name
    params, sub = {}, None
    for key, value in bnode.fields:
        if isinstance(value, Node):
            if key == "System" and sub is None:
                sub = value
            continue
        if key != "BlockType":
            params[key] = value
    block = Block(name=name, btype=btype, params=params, path=path)
    if sub is not None:
        block.system = _system_from_node(sub, path, name)
    return block


def _lines_from_node(lnode):
    src = lnode.get("SrcBlock")
    if src is None:
        return []
    src_port = _int(lnode.get("SrcPort"), 1)
    dsts = []

    def collect(node):
        dst = node.get("DstBlock")
        if dst is not None:
            dsts.append((str(dst), _int(node.get("DstPort"), 1)))
        for branch in node.all("Branch"):  # 一条信号线可以带多个 Branch 分支
            if isinstance(branch, Node):
                collect(branch)

    collect(lnode)
    return [Line(str(src), src_port, dst, dst_port) for dst, dst_port in dsts]


# ---------------------------------------------------------------------------
# 端口数量推断
# ---------------------------------------------------------------------------

def _sum_signs(raw):
    """把 Sum 的 Inputs 字符串（如 "+-"、"++"）转成符号列表 [1, -1]。"""
    if isinstance(raw, list):
        raw = "".join(str(x) for x in raw)
    text = str(raw) if raw is not None else "++"
    signs = [1 if ch == "+" else -1 for ch in text if ch in "+-"]
    return signs or [1, 1]


def _product_count(raw):
    if isinstance(raw, (int, float)):
        return max(int(round(raw)), 1)
    text = str(raw).strip() if raw is not None else "2"
    try:
        return max(int(text), 1)
    except ValueError:
        count = len([ch for ch in text if ch in "*/"])
        return max(count, 1)


def block_ports(block):
    """返回模块的 ``(输入端口数, 输出端口数)``。"""
    if block.system is not None:
        sys_blocks = block.system.blocks.values()
        n_in = max([_port_number(b) for b in sys_blocks if b.btype == "Inport"] or [0])
        n_out = max([_port_number(b) for b in sys_blocks if b.btype == "Outport"] or [0])
        return n_in, n_out
    ports = block.params.get("Ports")
    if isinstance(ports, list) and len(ports) >= 2:
        return _int(ports[0]), _int(ports[1])
    if block.btype == "Sum":
        return len(_sum_signs(block.params.get("Inputs", "++"))), 1
    if block.btype == "Product":
        return _product_count(block.params.get("Inputs", 2)), 1
    if block.btype in ("Constant", "Step", "Inport"):
        return 0, 1
    if block.btype == "Outport":
        return 1, 0
    return 1, 1


# ---------------------------------------------------------------------------
# 第二步：展平子系统
# ---------------------------------------------------------------------------

def _find_scope(system, subsystem):
    """定位要编译的子系统；返回 ``(子系统 System, 路径字符串)``。"""
    if subsystem in (None, ""):
        return system, ""
    target = str(subsystem).strip().strip("/\\")
    parts = [p for p in target.replace("\\", "/").split("/") if p]
    current, ok = system, True
    for part in parts:
        block = current.blocks.get(part)
        if block is None or block.system is None:
            ok = False
            break
        current = block.system
    if ok:
        return current, "/".join(parts)

    matches = {}

    def walk(sys_, prefix):
        for b in sys_.blocks.values():
            if b.system is not None:
                path = (prefix + "/" + b.name) if prefix else b.name
                if b.name == target or path == target or path.endswith("/" + target):
                    matches[path] = b
                walk(b.system, path)

    walk(system, "")
    if len(matches) == 1:
        path, block = next(iter(matches.items()))
        return block.system, path
    if len(matches) > 1:
        raise CompileError("子系统 %r 不唯一：%s" % (subsystem, "、".join(sorted(matches))))
    available = _list_subsystems(system)
    hint = ("可用子系统：" + "、".join(available)) if available else "模型中没有子系统"
    raise CompileError("找不到子系统 %r（%s）" % (subsystem, hint))


def _list_subsystems(system):
    found = []

    def walk(sys_, prefix):
        for b in sys_.blocks.values():
            if b.system is not None:
                path = (prefix + "/" + b.name) if prefix else b.name
                found.append(path)
                walk(b.system, path)

    walk(system, "")
    return found


class _Scope:
    """一个系统作用域：负责把模块端口解析为最终信号来源（driver）。"""

    def __init__(self, builder, system, path, in_drivers):
        self.builder = builder
        self.system = system
        self.path = path
        self.in_drivers = in_drivers
        self.dst = {}
        self.inports = {}
        self.outports = {}
        self._children = {}
        self._out_drivers = {}
        where = path or "<根系统>"
        for block in system.blocks.values():
            if block.btype == "Inport":
                self.inports[_port_number(block)] = block
            elif block.btype == "Outport":
                self.outports[_port_number(block)] = block
        for line in system.lines:
            key = (line.dst, line.dst_port - 1)
            if key in self.dst:
                raise CompileError("系统 %s 中模块 %s 的输入端口 %d 被多条连线驱动"
                                   % (where, line.dst, line.dst_port))
            self.dst[key] = (line.src, line.src_port - 1)

    def resolve(self, block_name, port0, busy=None):
        """返回驱动 ``(block_name, port0)`` 的最终来源；未连接返回 None。"""
        src = self.dst.get((block_name, port0))
        if src is None:
            return None
        return self._resolve_src(src[0], src[1], set() if busy is None else busy)

    def _resolve_src(self, name, port0, busy):
        where = self.path or "<根系统>"
        token = (id(self), name, port0)
        if token in busy:
            raise CompileError("系统 %s 的信号路由存在循环（涉及模块 %r）" % (where, name))
        block = self.system.blocks.get(name)
        if block is None:
            raise CompileError("系统 %s 的连线引用了不存在的模块 %r" % (where, name))
        if block.btype == "Inport":
            index = _port_number(block) - 1
            if 0 <= index < len(self.in_drivers):
                return self.in_drivers[index]
            raise CompileError("系统 %s 的 Inport %r（端口 %d）没有对应的外部输入"
                               % (where, name, index + 1))
        busy.add(token)
        try:
            if block.system is not None:
                return self.child(block, busy).out_driver(port0, busy)
            if block.btype == "Outport":
                raise CompileError("模块 %s（Outport）不产生输出信号" % block.path)
            n_out = block_ports(block)[1]
            if port0 >= n_out:
                raise CompileError("模块 %s 没有输出端口 %d" % (block.path, port0 + 1))
            return ("blk", self.builder.block_ids[id(block)], port0)
        finally:
            busy.discard(token)

    def child(self, block, busy):
        """取得（必要时创建）子系统对应的子作用域。"""
        cached = self._children.get(block.name)
        if cached is not None:
            return cached
        sub = block.system
        ports = sorted(_port_number(b) for b in sub.blocks.values() if b.btype == "Inport")
        n_in = ports[-1] if ports else 0
        in_drivers = [self.resolve(block.name, k, busy) for k in range(n_in)]
        child_scope = _Scope(self.builder, sub, block.path, in_drivers)
        self._children[block.name] = child_scope
        return child_scope

    def out_driver(self, port0, busy):
        if port0 in self._out_drivers:
            return self._out_drivers[port0]
        port = port0 + 1
        outport = self.outports.get(port)
        if outport is None:
            raise CompileError("子系统 %s 缺少输出端口 %d 对应的 Outport 模块"
                               % (self.path or "<根系统>", port))
        driver = self.resolve(outport.name, 0, busy)
        self._out_drivers[port0] = driver
        return driver


class _Builder:
    """给叶子模块编号（按模型书写顺序），并收集展平后的网表。"""

    def __init__(self):
        self.block_ids = {}
        self.flat_blocks = {}
        self._counter = 0

    def number(self, system):
        for block in system.blocks.values():
            if block.system is not None:
                self.number(block.system)
            elif block.btype not in ("Inport", "Outport"):
                self._counter += 1
                self.block_ids[id(block)] = self._counter

    def collect(self, scope):
        for block in scope.system.blocks.values():
            if block.btype in ("Inport", "Outport"):
                continue
            if block.system is not None:
                self.collect(scope.child(block, set()))
                continue
            bid = self.block_ids[id(block)]
            n_in, _ = block_ports(block)
            inputs = [scope.resolve(block.name, p) for p in range(n_in)]
            self.flat_blocks[bid] = FlatBlock(bid, block.path, block.btype, block.params, inputs)


def flatten_model(system, subsystem=None):
    """展平虚拟子系统，返回只含叶子模块的 :class:`FlatModel`。"""
    scope_system, scope_path = _find_scope(system, subsystem)
    in_ports = sorted(_port_number(b) for b in scope_system.blocks.values() if b.btype == "Inport")
    out_ports = sorted(_port_number(b) for b in scope_system.blocks.values() if b.btype == "Outport")
    n_in = in_ports[-1] if in_ports else 0
    n_out = out_ports[-1] if out_ports else 0

    builder = _Builder()
    builder.number(scope_system)
    root = _Scope(builder, scope_system, scope_path, [("in", k) for k in range(n_in)])
    builder.collect(root)
    outputs = [root.out_driver(k, set()) for k in range(n_out)]
    blocks = [builder.flat_blocks[i] for i in sorted(builder.flat_blocks)]
    return FlatModel(scope=scope_path or "<根系统>", blocks=blocks,
                     n_inputs=n_in, outputs=outputs)


# ---------------------------------------------------------------------------
# 第三步：拓扑排序与代数环检测
# ---------------------------------------------------------------------------

def topo_order(flat):
    """返回按计算先后排列的模块列表；直通块成环时抛出 AlgebraicLoopError。

    只有"直通块"（输出依赖当前输入）才需要排在其输入来源之后；
    UnitDelay / Integrator 的输出只取自状态，因此不作为被依赖约束的消费者。
    """
    by_id = {fb.id: fb for fb in flat.blocks}
    indegree = {fb.id: 0 for fb in flat.blocks}
    children = {fb.id: [] for fb in flat.blocks}
    for fb in flat.blocks:
        if fb.btype in STATE_BLOCKS:
            continue
        for drv in fb.inputs:
            if drv is not None and drv[0] == "blk":
                indegree[fb.id] += 1
                children[drv[1]].append(fb.id)

    # 就绪队列用最小堆维护：每次取编号最小的就绪模块，结果确定且为 O(n log n)
    ready = [fb.id for fb in flat.blocks if indegree[fb.id] == 0]
    heapq.heapify(ready)
    ordered = []
    while ready:
        bid = heapq.heappop(ready)
        ordered.append(by_id[bid])
        for child in children[bid]:
            indegree[child] -= 1
            if indegree[child] == 0:
                heapq.heappush(ready, child)

    if len(ordered) != len(flat.blocks):
        stuck = sorted(by_id[bid].path for bid, deg in indegree.items() if deg > 0)
        raise AlgebraicLoopError(
            "检测到代数环：模块 %s 构成直通环路（输出依赖当前输入）；"
            "可在反馈回路中插入 UnitDelay 打断环路" % "、".join(stuck))
    return ordered


# ---------------------------------------------------------------------------
# 第四步：生成 Lua 代码
# ---------------------------------------------------------------------------

def _to_number(raw, what):
    try:
        value = float(raw)
    except (TypeError, ValueError):
        raise CompileError("%s 不是有效数值：%r" % (what, raw))
    if not math.isfinite(value):
        raise CompileError("%s 必须是有限数值：%r" % (what, raw))
    return value


def _lua_number(value):
    value = float(value)
    if value == 0.0:
        return "0.0"
    return repr(value)


class _Ctx:
    """单个模块翻译时的上下文：参数读取 + 输入表达式。"""

    def __init__(self, fb, input_exprs, state_expr):
        self.fb = fb
        self.inputs = input_exprs
        self.state = state_expr

    def raw(self, key, default=None):
        value = self.fb.params.get(key)
        return default if value is None or value == "" else value

    def number(self, key, default=None):
        value = self.raw(key, None)
        if value is None:
            if default is None:
                raise CompileError("模块 %s（%s）缺少参数 %s" % (self.fb.path, self.fb.btype, key))
            return float(default)
        what = "模块 %s（%s）的参数 %s" % (self.fb.path, self.fb.btype, key)
        return _to_number(value, what)

    def input(self, index):
        return self.inputs[index] if index < len(self.inputs) else "0.0"


def _tr_constant(ctx):
    return _lua_number(ctx.number("Value", 0.0)), None


def _tr_step(ctx):
    t_step = _lua_number(ctx.number("Time", 1.0))
    before = _lua_number(ctx.number("Before", 0.0))
    after = _lua_number(ctx.number("After", 1.0))
    return "((t >= %s) and %s or %s)" % (t_step, after, before), None


def _tr_gain(ctx):
    gain = _lua_number(ctx.number("Gain", 1.0))
    return "(%s) * (%s)" % (gain, ctx.input(0)), None


def _tr_sum(ctx):
    if not ctx.inputs:
        return "0.0", None
    signs = _sum_signs(ctx.raw("Inputs", "++"))
    parts = []
    for i in range(len(ctx.inputs)):
        sign = signs[i] if i < len(signs) else 1
        if i == 0:
            parts.append("(%s)" % ctx.input(i) if sign > 0 else "-(%s)" % ctx.input(i))
        else:
            parts.append(("+ " if sign > 0 else "- ") + "(%s)" % ctx.input(i))
    return "(" + " ".join(parts) + ")", None


def _tr_product(ctx):
    if not ctx.inputs:
        return "1.0", None
    return "(" + " * ".join("(%s)" % ctx.input(i) for i in range(len(ctx.inputs))) + ")", None


def _tr_saturation(ctx):
    upper = _lua_number(ctx.number("UpperLimit", 0.5))
    lower = _lua_number(ctx.number("LowerLimit", -0.5))
    return "math.min(%s, math.max(%s, %s))" % (upper, lower, ctx.input(0)), None


def _tr_unit_delay(ctx):
    return ctx.state, "%s = %s" % (ctx.state, ctx.input(0))


def _tr_integrator(ctx):
    return ctx.state, "%s = %s + dt * (%s)" % (ctx.state, ctx.state, ctx.input(0))


_TRANSLATORS = {
    "Constant": _tr_constant,
    "Step": _tr_step,
    "Gain": _tr_gain,
    "Sum": _tr_sum,
    "Product": _tr_product,
    "Saturation": _tr_saturation,
    "UnitDelay": _tr_unit_delay,
    "Integrator": _tr_integrator,
}


def _driver_expr(driver):
    if driver is None:
        return "0.0"
    if driver[0] == "in":
        return "u%d" % (driver[1] + 1)
    return "b%d" % driver[1]


def _comment(text):
    return str(text).replace("\n", " ").replace("\r", " ")


def _state_initial(fb):
    """读取状态块的 InitialCondition 参数（缺省为 0）。"""
    raw = fb.params.get("InitialCondition")
    if raw in (None, ""):
        return 0.0
    what = "模块 %s（%s）的参数 InitialCondition" % (fb.path, fb.btype)
    return _to_number(raw, what)


def _translate_blocks(ordered):
    """把拓扑序中的模块逐个翻译成 (输出表达式, 状态更新语句)。

    返回 ``(translated, state_inits)``：
      translated 每项为 (FlatBlock, out_expr, update_stmt 或 None)；
      state_inits 每项为 (FlatBlock, 初始值)。
    先在内存中完成全部翻译，报错时不会留下半截输出。
    """
    translated, state_inits = [], []
    for fb in ordered:
        translator = _TRANSLATORS.get(fb.btype)
        if translator is None:
            raise CompileError("不支持的模块类型 %s（模块 %s）" % (fb.btype, fb.path))
        ctx = _Ctx(fb, [_driver_expr(d) for d in fb.inputs], "s[%d]" % fb.id)
        out_expr, update_stmt = translator(ctx)
        translated.append((fb, out_expr, update_stmt))
        if fb.btype in STATE_BLOCKS:
            state_inits.append((fb, _state_initial(fb)))
    return translated, state_inits


def _render_lua(flat, ordered, translated, state_inits, dt):
    """把翻译结果拼装成完整的 Lua 模块源码。"""
    n_stateful = len(state_inits)
    out_lines = []

    def w(line=""):
        out_lines.append(line)

    w("--[[")
    w("  simulink2lua mini -- 由 compiler.py 自动生成的 Lua 模块（请勿手改）")
    w("  作用域   : %s" % _comment(flat.scope))
    w("  模块数量 : %d（其中状态块 %d）" % (len(ordered), n_stateful))
    w("  输入/输出: %d / %d" % (flat.n_inputs, len(flat.outputs)))
    w("  默认步长 : %s 秒（Integrator 使用前向欧拉）" % _lua_number(dt))
    w("")
    w("  用法：")
    w("    local M = dofile(\"模块文件名.lua\")")
    w("    local mdl = M.new({ dt = 0.01 })   -- dt / t0 可省略")
    w("    local y = mdl:step({ u1, u2 })      -- 采样一步，返回各输出端口")
    w("    local y = mdl:step({ u1 }, 1.25)    -- 也可显式指定当前时间 t")
    w("    mdl:reset()                         -- 状态与时间复位")
    w("]]")
    w("local M = {}")
    w("")
    w("M.default_dt = %s" % _lua_number(dt))
    w("M.n_inputs = %d" % flat.n_inputs)
    w("M.n_outputs = %d" % len(flat.outputs))
    w("M.n_blocks = %d" % len(ordered))
    w("M.n_stateful = %d" % n_stateful)
    w("")
    w("local function init_state()")
    w("  local s = {}")
    for fb, init in state_inits:
        w("  s[%d] = %s  -- [%d] %s (%s)" % (fb.id, _lua_number(init), fb.id,
                                              _comment(fb.path), fb.btype))
    w("  return s")
    w("end")
    w("")
    w("function M.new(params)")
    w("  params = params or {}")
    w("  local self = setmetatable({}, { __index = M })")
    w("  self.dt = params.dt or M.default_dt")
    w("  self.t0 = params.t0 or 0.0")
    w("  self:reset()")
    w("  return self")
    w("end")
    w("")
    w("function M:reset()")
    w("  self.t = self.t0")
    w("  self.s = init_state()")
    w("  return self")
    w("end")
    w("")
    w("function M:step(u, t)")
    w("  u = u or {}")
    w("  t = t or self.t")
    w("  local dt = self.dt")
    w("  local s = self.s")
    for k in range(1, flat.n_inputs + 1):
        w("  local u%d = u[%d] or 0.0" % (k, k))
    w("")
    w("  -- 输出阶段：按拓扑序计算每个模块的输出")
    for fb, out_expr, _ in translated:
        w("  -- [%d] %s (%s)" % (fb.id, _comment(fb.path), fb.btype))
        w("  local b%d = %s" % (fb.id, out_expr))
    w("")
    w("  -- 状态更新阶段：状态块根据本步输入更新状态")
    updates = [(fb, stmt) for fb, _, stmt in translated if stmt]
    if updates:
        for fb, stmt in updates:
            w("  %s  -- [%d] %s (%s)" % (stmt, fb.id, _comment(fb.path), fb.btype))
    else:
        w("  -- （本模型没有状态块）")
    w("")
    w("  self.t = t + dt")
    outputs = [_driver_expr(d) for d in flat.outputs]
    w("  return { %s }" % ", ".join(outputs))
    w("end")
    w("")
    w("return M")
    w("")
    return "\n".join(out_lines)


def compile_model(text, subsystem=None, dt=0.01):
    """编译模型文本并返回 Lua 源码。

    四步流水线：build_system（解析）-> flatten_model（展平子系统）
    -> topo_order（拓扑排序 / 代数环检测）-> 翻译并渲染 Lua。
    """
    if not (isinstance(dt, (int, float)) and math.isfinite(float(dt)) and float(dt) > 0):
        raise CompileError("步长 dt 必须是正数，当前为 %r" % (dt,))
    dt = float(dt)
    flat = flatten_model(build_system(text), subsystem=subsystem)
    ordered = topo_order(flat)
    translated, state_inits = _translate_blocks(ordered)
    return _render_lua(flat, ordered, translated, state_inits, dt)
