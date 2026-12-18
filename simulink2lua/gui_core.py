"""GUI 无关的编译请求逻辑（供 Tk 界面和测试共用）。

把界面上的文本字段（模型路径、子系统、步长、参数定义、输出路径）转换为一次
编译 / 检查 / 网表导出操作，返回 ``RequestResult``。这里不依赖 tkinter，
因此在没有 Tk 的 Python 上也能单测。
"""
from __future__ import annotations

import math
import os
import re
from dataclasses import dataclass, field
from typing import List, Optional

from .cli import parse_defines
from .codegen import LuaGenerator
from .model import find_scope_system, load_model
from .netlist import flatten

_DEFINE_SPLIT = re.compile(r"\s*[,;\n]\s*(?=[A-Za-z_]\w*\s*=)")


@dataclass
class RequestResult:
    mode: str                      # "compile" | "check" | "netlist"
    lua: Optional[str] = None      # compile / check 模式生成的 Lua 源码
    netlist: Optional[str] = None  # netlist 模式的扁平网表文本
    summary: str = ""              # 一行摘要（不含"编译成功/检查通过"前缀）
    warnings: List[str] = field(default_factory=list)
    output_path: Optional[str] = None  # 实际写入的文件（仅 compile 模式）


def parse_defines_text(text: str) -> dict:
    """解析界面上的参数定义文本：``Kp=2.5, Ki=0.1`` 或每行一个 ``NAME=VALUE``。

    只在逗号/分号/换行后面紧跟 ``NAME=`` 时才切分，所以 ``K=[1,2]`` 这样的
    值内部的逗号不会被误拆。
    """
    items = [tok.strip() for tok in _DEFINE_SPLIT.split(text or "") if tok.strip()]
    return parse_defines(items)


def _scope_tag(scope_path: str) -> str:
    return " [%s]" % scope_path if scope_path else ""


def run_request(model_path: str, subsystem: str = "", dt: float = 0.01,
                defines: str = "", output: str = "", mode: str = "compile",
                style: str = "module", func_name: str = "") -> RequestResult:
    """执行一次请求；失败时抛出 ``SimulinkLuaError`` / ``ValueError``。

    ``style`` 为 ``"flat"``（生成 ``function NAME(t, p1..pN, g1..gM)`` 平铺函数，
    时间/全局变量都走参数，步长由函数按相邻 t 自行计算，状态在函数外）
    或 ``"module"``（默认，旧的函数式/对象式模块）。
    ``func_name`` 只在 flat 样式下生效，缺省取子系统名。
    GUI 界面默认选择 flat。
    """
    if mode not in ("compile", "check", "netlist"):
        raise ValueError("未知的操作类型：%r" % (mode,))
    if style not in ("flat", "module"):
        raise ValueError("未知的输出样式：%r" % (style,))

    model_path = (model_path or "").strip()
    if not model_path:
        raise ValueError("请先选择模型文件（.mdl 或 .slx）")
    if not os.path.isfile(model_path):
        raise ValueError("模型文件不存在：%s" % model_path)
    if not (isinstance(dt, (int, float)) and math.isfinite(float(dt)) and float(dt) > 0.0):
        raise ValueError("步长 dt 必须是正数，当前为 %r" % (dt,))
    dt = float(dt)

    env = parse_defines_text(defines)
    sub = (subsystem or "").strip() or None
    root = load_model(model_path)
    scope_system, scope_path = find_scope_system(root, sub)
    flat = flatten(root, scope_system, scope_path, source=model_path, env=env)
    warnings = list(flat.warnings)
    label = os.path.basename(model_path) + _scope_tag(scope_path)

    if mode == "netlist":
        summary = "%s：%d 个模块，%d 入 %d 出" % (
            label, len(flat.blocks), flat.n_inputs, len(flat.outputs))
        return RequestResult(mode=mode, netlist=flat.describe(), summary=summary, warnings=warnings)

    gen = LuaGenerator(flat, env=env, dt=dt, source_label=os.path.basename(model_path))
    if style == "flat":
        lua = gen.generate_function(func_name=func_name)
        style_tag = "平铺函数"
    else:
        lua = gen.generate()
        style_tag = "模块"
    n_blocks = gen.count_blocks()
    n_stateful = sum(1 for bid in gen.order if gen.contexts[bid].init_lines)
    detail = "%s：%d 个模块，%d 个有状态，%d 入 %d 出，%d 行" % (
        style_tag, n_blocks, n_stateful, flat.n_inputs, len(flat.outputs), lua.count("\n"))

    out_path = None
    if mode == "compile":
        out_path = (output or "").strip() or os.path.splitext(model_path)[0] + ".lua"
        out_dir = os.path.dirname(os.path.abspath(out_path))
        if not os.path.isdir(out_dir):
            raise ValueError("输出目录不存在：%s" % out_dir)
        with open(out_path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(lua)
        summary = "%s → %s（%s）" % (label, out_path, detail)
    else:
        summary = "%s（%s，未写入文件）" % (label, detail)
    return RequestResult(mode=mode, lua=lua, summary=summary, warnings=warnings, output_path=out_path)
