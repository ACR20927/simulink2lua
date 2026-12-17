"""Block semantics: one translation function per Simulink block type.

Every function receives a :class:`Ctx`.  It emits Lua statements into the
block's output phase (``c.emit`` / ``c.let``), optionally declares persistent
state (``c.state``) and state-update code (``c.update``) and finally provides
the per-port output expressions through ``c.set([...])``.

Generated code contract
-----------------------
* ``s``      : table of block states, indexed by block id
* ``v``      : table of block outputs, ``v[id][port]`` (1-based port)
* ``S``      : local alias of ``s[id]`` inside a stateful block's code
* ``t``, ``dt`` : current time / step size
* ``in1..``  : scope input signals (arrays)
* ``rt``     : runtime library (see runtime.lua)
"""
from __future__ import annotations

import json
import math
import re
from typing import Any, Callable, Dict, List, Optional

from .errors import ParamError, UnsupportedBlockError
from .matlab_expr import ExprError, Mat, coerce, to_matrix, to_scalar, to_vector
from .model import Block, parse_signs

__all__ = ["SPECS", "Ctx", "direct_feedthrough", "lua_num", "lua_arr", "lua_rows",
           "lua_int_arr", "lua_str"]


# ----------------------------------------------------------------------------
# Lua literal formatting
# ----------------------------------------------------------------------------

def lua_num(x: float) -> str:
    x = float(x)
    if math.isnan(x):
        return "(0/0)"
    if math.isinf(x):
        return "(1/0)" if x > 0 else "(-1/0)"
    if x == 0.0:
        return "0.0"
    s = repr(x)
    if "e" not in s and "." not in s:
        s += ".0"
    return s


def lua_arr(values) -> str:
    vals = [float(v) for v in values]
    if not vals:
        return "{ }"
    return "{ " + ", ".join(lua_num(v) for v in vals) + " }"


def lua_int_arr(values) -> str:
    vals = [int(v) for v in values]
    if not vals:
        return "{ }"
    return "{ " + ", ".join(str(v) for v in vals) + " }"


def lua_rows(mat) -> str:
    if isinstance(mat, Mat):
        rows = mat.rows
    elif isinstance(mat, (list, tuple)):
        rows = [[float(x) for x in r] if isinstance(r, (list, tuple)) else [float(r)] for r in mat]
    else:
        rows = [[float(mat)]]
    if not rows:
        return "{ }"
    return "{ " + ", ".join(lua_arr(r) for r in rows) + " }"


def lua_str(s: str) -> str:
    return json.dumps(str(s))


# ----------------------------------------------------------------------------
# registry
# ----------------------------------------------------------------------------
SPECS: Dict[str, Callable] = {}


def _spec(*type_names: str, dft=True):
    def deco(fn):
        fn.dft = dft
        for n in type_names:
            SPECS[n] = fn
        return fn
    return deco


_REQ = object()


class _Ins(list):
    def __init__(self, items, ctx):
        super().__init__(items)
        self._ctx = ctx

    def __getitem__(self, i):
        try:
            return list.__getitem__(self, i)
        except IndexError:
            raise ParamError("%s (%s): needs more than %d input port(s) but the block only has %d"
                             % (self._ctx.fb.path, self._ctx.block.block_type, len(self), len(self)))


class Ctx:
    def __init__(self, fb, gen):
        self.fb = fb
        self.block: Block = fb.block
        self.gen = gen
        self.env = gen.env
        self.id = fb.id
        self.lines: List[str] = []
        self.update_lines: List[str] = []
        self.init_lines: List[str] = []
        self._outputs: Optional[List[str]] = None
        self._ntmp = 0
        self.has_state = False
        self.ins = _Ins([gen.driver_expr(d) for d in fb.inputs], self)

    # -- code emission -------------------------------------------------------
    def emit(self, line: str):
        self.lines.append(line)

    def let(self, expr: str) -> str:
        self._ntmp += 1
        name = "t%d" % self._ntmp
        self.lines.append("local %s = %s" % (name, expr))
        return name

    def set(self, exprs: List[str]):
        if self._outputs is not None:
            raise RuntimeError("outputs already set for " + self.fb.path)
        self._outputs = list(exprs)

    def update(self, line: str):
        self.update_lines.append(line)

    def state(self, *lines: str):
        self.has_state = True
        self.init_lines.extend(lines)

    @property
    def outputs(self) -> Optional[List[str]]:
        return self._outputs

    # -- parameter access ----------------------------------------------------
    def raw(self, name: str, default=None):
        v = self.block.params.get(name)
        if v is None or v == "":
            return default
        return v

    def has(self, name: str) -> bool:
        v = self.block.params.get(name)
        return v is not None and v != ""

    def _err(self, name, raw, exc):
        return ParamError("%s (%s): parameter %r = %r: %s"
                          % (self.fb.path, self.block.block_type, name, raw, exc))

    def _eval(self, name: str, raw):
        try:
            return coerce(raw, self.env)
        except ExprError as exc:
            raise self._err(name, raw, exc)

    def num(self, name: str, default=_REQ) -> float:
        raw = self.raw(name)
        if raw is None:
            if default is _REQ:
                raise ParamError("%s (%s): missing parameter %r"
                                 % (self.fb.path, self.block.block_type, name))
            return float(default)
        val = self._eval(name, raw)
        try:
            return to_scalar(val, "parameter %s" % name)
        except ExprError as exc:
            raise self._err(name, raw, exc)

    def vec(self, name: str, default=_REQ) -> List[float]:
        raw = self.raw(name)
        if raw is None:
            if default is _REQ:
                raise ParamError("%s (%s): missing parameter %r"
                                 % (self.fb.path, self.block.block_type, name))
            if isinstance(default, (list, tuple)):
                return [float(x) for x in default]
            return [float(default)]
        val = self._eval(name, raw)
        try:
            return to_vector(val, "parameter %s" % name)
        except ExprError as exc:
            raise self._err(name, raw, exc)

    def mat(self, name: str, default=_REQ) -> Mat:
        raw = self.raw(name)
        if raw is None:
            if default is _REQ:
                raise ParamError("%s (%s): missing parameter %r"
                                 % (self.fb.path, self.block.block_type, name))
            return to_matrix(default)
        val = self._eval(name, raw)
        return to_matrix(val)

    def str(self, name: str, default: str = "") -> str:
        raw = self.raw(name)
        if raw is None:
            return default
        if isinstance(raw, float) and raw.is_integer():
            return str(int(raw))
        return str(raw).strip()

    def flag(self, name: str, default: bool = False) -> bool:
        raw = self.raw(name)
        if raw is None:
            return default
        if isinstance(raw, bool):
            return raw
        if isinstance(raw, (int, float)):
            return bool(raw)
        s = str(raw).strip().lower()
        if s in ("on", "true", "yes", "1"):
            return True
        if s in ("off", "false", "no", "0"):
            return False
        raise ParamError("%s (%s): parameter %r = %r is not a boolean flag"
                         % (self.fb.path, self.block.block_type, name, raw))

    # -- misc helpers --------------------------------------------------------
    def fold_add(self, parts: List[str]) -> str:
        """Fold a list of Lua expressions with rt.add, using temps for long lists."""
        if not parts:
            return "rt.ZERO"
        if len(parts) == 1:
            return parts[0]
        if len(parts) <= 4:
            expr = parts[0]
            for p in parts[1:]:
                expr = "rt.add(%s, %s)" % (expr, p)
            return expr
        acc = self.let(parts[0])
        for p in parts[1:]:
            self.emit("%s = rt.add(%s, %s)" % (acc, acc, p))
        return acc

    def fold_op(self, fn: str, parts: List[str]) -> str:
        if not parts:
            return "rt.ZERO"
        if len(parts) == 1:
            return parts[0]
        if len(parts) <= 4:
            expr = parts[0]
            for p in parts[1:]:
                expr = "%s(%s, %s)" % (fn, expr, p)
            return expr
        acc = self.let(parts[0])
        for p in parts[1:]:
            self.emit("%s = %s(%s, %s)" % (acc, fn, acc, p))
        return acc


# ----------------------------------------------------------------------------
# sources
# ----------------------------------------------------------------------------

def _is_ignored_calvar(block: Block) -> bool:
    """Calibration placeholder constants (``ECCalVar*``) are ignored.

    Models generated from calibration tooling contain Constant blocks named
    ``ECCalVar1``, ``ECCalVar2``, ... whose Value is a MATLAB workspace
    calibration variable name (e.g. ``wz_meca_input``).  The compiler cannot
    resolve those symbols offline, so these blocks are uniformly compiled as
    0 without evaluating their Value parameter.
    """
    return str(getattr(block, "name", "") or "").strip().lower().startswith("eccalvar")


@_spec("Constant")
def _constant(c: Ctx):
    if _is_ignored_calvar(c.block):
        c.emit("-- ignored ECCalVar calibration constant (compiled as 0)")
        c.set(["{ 0.0 }"])
        return
    # Simulink's default Constant value is 1 (omitted from saved files when default)
    c.set([lua_arr(c.vec("Value", 1.0))])


@_spec("Ground")
def _ground(c: Ctx):
    c.set(["{ 0.0 }"])


@_spec("Clock")
def _clock(c: Ctx):
    c.set(["{ t }"])


@_spec("DigitalClock")
def _digital_clock(c: Ctx):
    ts = c.num("SampleTime", 1.0)
    c.set(["rt.dclock(t, %s)" % lua_num(ts)])


@_spec("Step")
def _step(c: Ctx):
    tstep = c.num("Time", 1.0)
    before = c.vec("Before", 0.0)
    after = c.vec("After", 1.0)
    c.set(["rt.sel(t >= %s, %s, %s)" % (lua_num(tstep), lua_arr(after), lua_arr(before))])


@_spec("Ramp")
def _ramp(c: Ctx):
    slope = c.vec("slope", 1.0)
    start = c.vec("start", 0.0)
    init = c.vec("InitialOutput", 0.0)
    c.set(["rt.add(%s, rt.mul(%s, rt.max(rt.sub({ t }, %s), { 0.0 })))"
           % (lua_arr(init), lua_arr(slope), lua_arr(start))])


@_spec("Sin", "Sine Wave")
def _sine(c: Ctx):
    amp = c.vec("Amplitude", 1.0)
    bias = c.vec("Bias", 0.0)
    stype = c.str("SineType", "Time based").lower()
    freq = c.vec("Frequency", 1.0)
    phase = c.vec("Phase", 0.0)
    if "sample" in stype:
        ts = c.num("SampleTime", 0.01)
        samples = c.num("Samples", 10.0)
        offset = c.num("Offset", 0.0)
        c.set(["rt.sine_sample(t, %s, %s, %s, %s, %s)"
               % (lua_num(ts), lua_num(samples), lua_num(offset), lua_arr(amp), lua_arr(bias))])
        return
    ang = "rt.add(rt.mul(%s, { t }), %s)" % (lua_arr(freq), lua_arr(phase))
    c.set(["rt.add(rt.mul(%s, rt.sin(%s)), %s)" % (lua_arr(amp), ang, lua_arr(bias))])


@_spec("PulseGenerator", "Pulse Generator", "Pulse", "DiscretePulseGenerator")
def _pulse(c: Ctx):
    amp = c.vec("Amplitude", 1.0)
    ptype = c.str("PulseType", "Time based").lower()
    period = c.num("Period", 10.0)
    width = c.num("PulseWidth", 50.0)
    phase = c.num("PhaseDelay", 0.0)
    if "sample" in ptype:
        ts = c.num("SampleTime", 0.01)
        c.set(["rt.pulse_sample(t, %s, %s, %s, %s, %s, { 0.0 })"
               % (lua_num(ts), lua_num(period), lua_num(width), lua_num(phase), lua_arr(amp))])
    else:
        c.set(["rt.pulse(t, %s, %s, %s, %s, { 0.0 })"
               % (lua_num(phase), lua_num(period), lua_num(width), lua_arr(amp))])


@_spec("RandomNumber", "Random Number")
def _random(c: Ctx):
    mean = c.vec("Mean", 0.0)
    var = c.vec("Variance", 1.0)
    seed = c.num("Seed", 0.0)
    c.state("s[%d] = { rng = rt.rng(%s) }" % (c.id, lua_num(seed)))
    c.set(["S.rng:gauss(%s, %s)" % (lua_arr(mean), lua_arr(var))])


# ----------------------------------------------------------------------------
# arithmetic / math
# ----------------------------------------------------------------------------

@_spec("Gain")
def _gain(c: Ctx):
    g = c.mat("Gain", 1.0)
    mode = c.str("Multiplication", "Element-wise(K.*u)").lower()
    u = c.ins[0]
    if isinstance(g, Mat) and "matrix" in mode and g.shape != (1, 1):
        c.set(["rt.matvec(%s, %s)" % (lua_rows(g), u)])
    else:
        vals = g.flat() if isinstance(g, Mat) else [float(g)]
        c.set(["rt.mul(%s, %s)" % (lua_arr(vals), u)])


@_spec("Sum", "Add")
def _sum(c: Ctx):
    signs = parse_signs(c.block)
    n = len(c.ins)
    if len(signs) < n:
        signs = signs + [1] * (n - len(signs))
    terms = [(signs[i], c.ins[i]) for i in range(n)]
    if not terms:
        c.set(["{ 0.0 }"])
        return
    sgn0, v0 = terms[0]
    first = v0 if sgn0 > 0 else "rt.neg(%s)" % v0
    if len(terms) == 1:
        c.set([first])
        return
    if len(terms) <= 4:
        expr = first
        for sgn, v in terms[1:]:
            expr = "rt.%s(%s, %s)" % ("add" if sgn > 0 else "sub", expr, v)
        c.set([expr])
        return
    acc = c.let(first)
    for sgn, v in terms[1:]:
        c.emit("%s = rt.%s(%s, %s)" % (acc, "add" if sgn > 0 else "sub", acc, v))
    c.set([acc])


def _product_ops(raw, n_inputs: int) -> List[str]:
    if raw is None:
        return ["*"] * n_inputs
    if isinstance(raw, (int, float)) and not isinstance(raw, bool):
        return ["*"] * n_inputs
    if isinstance(raw, list):
        raw = "".join(str(x) for x in raw)
    s = str(raw).strip()
    if re.fullmatch(r"\d+", s):
        return ["*"] * n_inputs
    ops = [ch for ch in s if ch in "*/"]
    if not ops:
        ops = ["*"] * n_inputs
    while len(ops) < n_inputs - 1:
        ops.append("*")
    return ops


@_spec("Product")
def _product(c: Ctx):
    mode = c.str("Multiplication", "Element-wise(.*)").lower()
    if "matrix" in mode:
        raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                      "matrix multiplication mode of the Product block is not supported")])
    ins = list(c.ins)
    if not ins:
        c.set(["{ 1.0 }"])
        return
    if len(ins) == 1:
        c.set([ins[0]])
        return
    ops = _product_ops(c.raw("Inputs"), len(ins))
    expr = ins[0]
    for i in range(1, len(ins)):
        # ops[i] belongs to input i (ops[0] describes the first input)
        op = ops[i] if i < len(ops) else "*"
        expr = "rt.%s(%s, %s)" % ("mul" if op == "*" else "div", expr, ins[i])
    c.set([expr])


@_spec("Divide")
def _divide(c: Ctx):
    raw = c.raw("Inputs", "*/")
    if isinstance(raw, list):
        raw = "".join(str(x) for x in raw)
    ops = [ch for ch in str(raw) if ch in "*/"] or ["*", "/"]
    ins = list(c.ins)
    if not ins:
        raise ParamError("%s (Divide): no inputs" % c.fb.path)
    if ops[0] == "*":
        acc = ins[0]
    else:
        acc = "rt.div({ 1.0 }, %s)" % ins[0]
    for i in range(1, len(ins)):
        ch = ops[i] if i < len(ops) else "*"
        acc = "rt.%s(%s, %s)" % ("mul" if ch == "*" else "div", acc, ins[i])
    c.set([acc])


_UNARY_MATH = {
    "exp": "rt.exp", "log": "rt.log", "log10": "rt.log10", "log2": "rt.log2",
    "10^u": "rt.pow10", "square": "rt.square", "sqrt": "rt.sqrt",
    "reciprocal": "rt.reciprocal",
    "conj": None, "transpose": None, "hermitian": None,
    "sin": "rt.sin", "cos": "rt.cos", "tan": "rt.tan",
    "asin": "rt.asin", "acos": "rt.acos", "atan": "rt.atan",
    "sinh": "rt.sinh", "cosh": "rt.cosh", "tanh": "rt.tanh",
    "asinh": "rt.asinh", "acosh": "rt.acosh", "atanh": "rt.atanh",
}
_BINARY_MATH = {
    "pow": "rt.pow", "hypot": "rt.hypot", "rem": "rt.rem", "mod": "rt.mod",
    "atan2": "rt.atan2",
}


@_spec("Math", "Math Function", "MathFunction")
def _math(c: Ctx):
    op = c.str("Operator", "exp").strip()
    key = re.sub(r"\s+", "", op).lower()
    if key in _BINARY_MATH:
        c.set(["%s(%s, %s)" % (_BINARY_MATH[key], c.ins[0], c.ins[1])])
        return
    if key in _UNARY_MATH:
        fn = _UNARY_MATH[key]
        c.set([c.ins[0] if fn is None else "%s(%s)" % (fn, c.ins[0])])
        return
    raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                  "Math operator %r is not supported" % op)])


@_spec("Trigonometry", "Trigonometric Function", "TrigonometricFunction")
def _trig(c: Ctx):
    op = c.str("Operator", "sin").strip().lower()
    if op == "atan2":
        c.set(["rt.atan2(%s, %s)" % (c.ins[0], c.ins[1])])
        return
    fn = _UNARY_MATH.get(op)
    if not fn:
        raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                      "trigonometric operator %r is not supported" % op)])
    c.set(["%s(%s)" % (fn, c.ins[0])])


@_spec("Rounding", "Rounding Function", "RoundingFunction")
def _rounding(c: Ctx):
    op = c.str("Operator", "floor").strip().lower()
    fn = {"floor": "rt.floor", "ceil": "rt.ceil", "round": "rt.round", "fix": "rt.fix"}.get(op)
    if fn is None:
        raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                      "rounding operator %r is not supported" % op)])
    c.set(["%s(%s)" % (fn, c.ins[0])])


@_spec("UnaryMinus", "Unary Minus")
def _unary_minus(c: Ctx):
    c.set(["rt.neg(%s)" % c.ins[0]])


@_spec("Abs")
def _abs(c: Ctx):
    c.set(["rt.abs(%s)" % c.ins[0]])


@_spec("Sign", "Signum")
def _sign(c: Ctx):
    c.set(["rt.sign(%s)" % c.ins[0]])


@_spec("Sqrt")
def _sqrt(c: Ctx):
    c.set(["rt.sqrt(%s)" % c.ins[0]])


@_spec("Bias")
def _bias(c: Ctx):
    c.set(["rt.add(%s, %s)" % (c.ins[0], lua_arr(c.vec("Bias", 0.0)))])


@_spec("Saturation", "Saturate")
def _saturation(c: Ctx):
    lo = c.vec("LowerLimit", -0.5)
    hi = c.vec("UpperLimit", 0.5)
    c.set(["rt.sat(%s, %s, %s)" % (c.ins[0], lua_arr(lo), lua_arr(hi))])


@_spec("Saturation Dynamic", "SaturationDynamic")
def _saturation_dynamic(c: Ctx):
    # ports (Simulink R2024b, verified empirically): 1 = up (upper limit),
    # 2 = u (input), 3 = lo (lower limit)
    c.set(["rt.sat(%s, %s, %s)" % (c.ins[1], c.ins[2], c.ins[0])])


@_spec("DeadZone", "Dead Zone")
def _deadzone(c: Ctx):
    if c.has("LowerValue"):
        lo = c.vec("LowerValue")
    else:
        lo = c.vec("StartOfDeadZone", -0.5)
    if c.has("UpperValue"):
        hi = c.vec("UpperValue")
    else:
        hi = c.vec("EndOfDeadZone", 0.5)
    c.set(["rt.deadzone(%s, %s, %s)" % (c.ins[0], lua_arr(lo), lua_arr(hi))])


@_spec("MinMax")
def _minmax(c: Ctx):
    fn = c.str("Function", "min").strip().lower()
    if fn not in ("min", "max"):
        raise ParamError("%s (MinMax): unknown Function %r" % (c.fb.path, fn))
    parts = list(c.ins)
    if not parts:
        raise ParamError("%s (MinMax): no inputs" % c.fb.path)
    c.set([c.fold_op("rt.%s" % fn, parts)])


@_spec("DotProduct")
def _dotproduct(c: Ctx):
    c.set(["rt.sumv(rt.mul(%s, %s))" % (c.ins[0], c.ins[1])])


# ----------------------------------------------------------------------------
# relational / logical / switching
# ----------------------------------------------------------------------------

@_spec("RelOp", "Relational Operator", "RelationalOperator")
def _relop(c: Ctx):
    op = c.str("Operator", ">=").strip().replace("!=", "~=")
    c.set(['rt.rel(%s, %s, %s)' % (lua_str(op), c.ins[0], c.ins[1])])


@_spec("Compare To Constant", "CompareToConstant", "Compare To Zero", "CompareToZero")
def _compare_to_constant(c: Ctx):
    op = c.str("relop", ">=").strip().replace("!=", "~=")
    if c.block.block_type in ("Compare To Zero", "CompareToZero"):
        k = [0.0]
    else:
        k = c.vec("const", 0.0)
    c.set(["rt.rel(%s, %s, %s)" % (lua_str(op), c.ins[0], lua_arr(k))])


@_spec("Logic", "Logical Operator", "LogicalOperator")
def _logic(c: Ctx):
    op = c.str("Operator", "AND").strip().lower()
    ins = list(c.ins)
    if op == "not":
        c.set(['rt.logic("not", %s)' % ins[0]])
        return
    if not ins:
        c.set(["{ 1.0 }"])
        return
    if len(ins) == 1:
        c.set(['rt.logic("%s", %s, %s)' % (op, ins[0], ins[0])])
        return
    if op in ("nand", "nor"):
        base = "and" if op == "nand" else "or"
        expr = ins[0]
        for v in ins[1:]:
            expr = 'rt.logic("%s", %s, %s)' % (base, expr, v)
        c.set(['rt.logic("not", %s)' % expr])
        return
    expr = ins[0]
    for v in ins[1:]:
        expr = 'rt.logic("%s", %s, %s)' % (op, expr, v)
    c.set([expr])


@_spec("CombinatorialLogic")
def _comb_logic(c: Ctx):
    tbl = c.mat("TruthTable")
    if tbl.shape[0] == 0:
        raise ParamError("%s (CombinatorialLogic): empty TruthTable" % c.fb.path)
    c.set(["rt.comb(%s, %s)" % (lua_rows(tbl), ", ".join(c.ins))])


@_spec("Switch")
def _switch(c: Ctx):
    crit = c.str("Criteria", "u2 >= Threshold").strip()
    thr = c.vec("Threshold", 0.0)
    u1, u2, u3 = c.ins[0], c.ins[1], c.ins[2]
    m = re.search(r"(>=|<=|==|~=|!=|>|<)", crit)
    op = m.group(1).replace("!=", "~=") if m else ">="
    if "threshold" in crit.lower():
        cond = "rt.rel(%s, %s, %s)" % (lua_str(op), u2, lua_arr(thr))
    else:
        cond = 'rt.rel("%s", %s, { 0.0 })' % (op, u2)
    c.set(["rt.sel(%s, %s, %s)" % (cond, u1, u3)])


@_spec("MultiportSwitch", "MultiPortSwitch")
def _multiport_switch(c: Ctx):
    ctrl = c.ins[0]
    data = list(c.ins)[1:]
    if not data:
        raise ParamError("%s (MultiportSwitch): no data inputs" % c.fb.path)
    order = c.str("DataPortOrder", "One-based contiguous").strip().lower()
    default_sel = c.str("DataPortForDefault", "Last data port").strip().lower()
    if "specify" in order:
        idx_vals = [int(round(x)) for x in c.vec("DataPortIndices")]
        data_only = list(data)
        if "additional" in default_sel:
            default_expr = data[-1]
            data_only = data[:-1]
        elif "first" in default_sel:
            default_expr = data[0]
        else:
            default_expr = data[-1]
        if len(idx_vals) < len(data_only):
            raise ParamError("%s (MultiportSwitch): DataPortIndices has %d entries for %d data ports"
                             % (c.fb.path, len(idx_vals), len(data_only)))
    else:
        if "zero" in order:
            base = 0
        elif "one" in order:
            base = 1
        else:
            raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                          "DataPortOrder %r is not supported" % order)])
        if "additional" in default_sel:
            data_only = data[:-1]
            default_expr = data[-1]
        elif "first" in default_sel:
            data_only = data
            default_expr = data[0]
        else:
            data_only = data
            default_expr = data[-1]
        idx_vals = [base + k for k in range(len(data_only))]
    # Simulink truncates the control input toward zero to pick the data port
    ctrl_round = "rt.fix(%s)" % ctrl
    cur = default_expr
    for k in range(len(data_only) - 1, -1, -1):
        cond = 'rt.rel("==", %s, { %s })' % (ctrl_round, lua_num(float(idx_vals[k])))
        cur = "rt.sel(%s, %s, %s)" % (cond, data_only[k], cur)
    c.set([cur])


@_spec("ManualSwitch", "Manual Switch")
def _manual_switch(c: Ctx):
    # .slx stores "CurrentSetting": 0 routes the second input, 1 the first one
    # (verified against Simulink R2024b).  The legacy "Sw" flag keeps the
    # intuitive mapping 0 -> first input, 1 -> second input.
    if c.has("CurrentSetting"):
        sw = c.str("CurrentSetting", "0").strip().lower()
        pick = 0 if sw in ("1", "on", "true") else 1
    else:
        sw = c.str("Sw", "0").strip().lower()
        pick = 1 if sw in ("1", "on", "true") else 0
    c.set([c.ins[pick]])


# ----------------------------------------------------------------------------
# routing
# ----------------------------------------------------------------------------

@_spec("Mux", "BusCreator", "Concatenate")
def _mux(c: Ctx):
    if not c.ins:
        c.set(["{ }"])
        return
    c.set(["rt.mux(%s)" % ", ".join(c.ins)])


def _demux_impl(c: Ctx, n_out: int):
    if n_out <= 0:
        raise ParamError("%s (%s): block has no outputs" % (c.fb.path, c.block.block_type))
    u = c.ins[0]
    names = ["d%d" % (k + 1) for k in range(n_out)]
    widths = None
    raw = c.raw("Outputs")
    if isinstance(raw, list) and len(raw) > 1 and all(isinstance(x, (int, float)) for x in raw):
        widths = [int(round(float(x))) for x in raw]
    elif isinstance(raw, str) and "[" in raw:
        try:
            vals = to_vector(coerce(raw, c.env))
            if len(vals) > 1:
                widths = [int(round(x)) for x in vals]
        except ExprError:
            widths = None
    if widths and len(widths) == n_out:
        c.emit("local %s = rt.split(%s, %s)" % (", ".join(names), u, lua_int_arr(widths)))
    else:
        c.emit("local %s = rt.demux(%s, %d)" % (", ".join(names), u, n_out))
    c.set(names)


@_spec("Demux")
def _demux(c: Ctx):
    from .model import block_ports
    _, n_out = block_ports(c.block)
    _demux_impl(c, n_out)


@_spec("BusSelector")
def _bus_selector(c: Ctx):
    from .model import block_ports
    _, n_out = block_ports(c.block)
    _demux_impl(c, n_out)


@_spec("Selector")
def _selector(c: Ctx):
    mode = c.str("IndexMode", "One-based").lower()
    one_based = "one" in mode
    if c.has("IndexOptions"):
        option = c.str("IndexOptions", "Index vector (dialog)").lower()
    else:
        option = c.str("IndexOption", "Index vector (dialog)").lower()
    option = option.replace("_", " ")
    u = c.ins[0]
    if "select all" in option:
        c.set([u])
        return
    if "index vector (port)" in option:
        if len(c.ins) < 2:
            raise ParamError("%s (Selector): index port is not connected" % c.fb.path)
        c.set(["rt.select_dyn(%s, %s, %s)" % (u, c.ins[-1], "true" if one_based else "false")])
        return
    if "index vector (dialog)" in option:
        if c.has("Indices"):
            vals = c.vec("Indices")
        elif c.has("IndexVector"):
            vals = c.vec("IndexVector")
        elif c.has("Index"):
            vals = c.vec("Index")
        else:
            raise ParamError("%s (Selector): missing parameter 'Indices'" % c.fb.path)
        ints = [int(round(x)) for x in vals]
        c.set(["rt.select(%s, %s, %s)" % (u, lua_int_arr(ints), "true" if one_based else "false")])
        return
    raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                  "Selector IndexOption %r is not supported" % option)])


def _passthrough(c: Ctx):
    c.set([c.ins[0]])


for _alias in ("SignalConversion", "SignalSpecification", "DataTypeConversion",
               "Squeeze", "Reshape", "Signal Specification", "Data Type Conversion",
               "Signal Conversion"):
    SPECS[_alias] = _passthrough
_passthrough.dft = True


# ----------------------------------------------------------------------------
# discrete-time blocks
# ----------------------------------------------------------------------------

@_spec("UnitDelay", dft=False)
def _unit_delay(c: Ctx):
    ic = c.vec("InitialCondition", 0.0)
    c.state("s[%d] = { v = %s }" % (c.id, lua_arr(ic)))
    c.set(["S.v"])
    c.update("S.v = %s" % c.ins[0])


@_spec("ZeroOrderHold")
def _zoh(c: Ctx):
    # single-rate model: a zero-order hold at the base rate is transparent
    c.set([c.ins[0]])


@_spec("Delay", dft=False)
def _delay(c: Ctx):
    n = int(round(c.num("DelayLength", 1.0)))
    if n <= 0:
        c.set([c.ins[0]])
        return
    ic = c.vec("InitialCondition", 0.0)
    buf = ", ".join(lua_arr(ic) for _ in range(n))
    c.state("s[%d] = { buf = { %s }, head = 1 }" % (c.id, buf))
    c.set(["S.buf[S.head]"])
    c.update("S.buf[S.head] = %s" % c.ins[0])
    c.update("S.head = S.head %% %d + 1" % n)


def _disc_int_dft(block: Block, env) -> bool:
    method = str(block.params.get("IntegratorMethod", "")).lower()
    return "forward" not in method


@_spec("DiscreteIntegrator", "Discrete-Time Integrator")
def _discrete_integrator(c: Ctx):
    method = c.str("IntegratorMethod", "Integration: Forward Euler").strip().lower()
    if c.has("gainval"):
        gain = c.num("gainval", 1.0)
    elif c.has("Gain"):
        gain = c.num("Gain", 1.0)
    else:
        gain = 1.0
    ic = c.vec("InitialCondition", 0.0)
    limit = c.flag("LimitOutput", False)
    hi = c.vec("UpperSaturationLimit", float("inf"))
    lo = c.vec("LowerSaturationLimit", float("-inf"))

    def clamp(expr: str) -> str:
        if not limit:
            return expr
        return "rt.sat(%s, %s, %s)" % (expr, lua_arr(lo), lua_arr(hi))

    u = c.ins[0]
    kdt = "rt.mul({ %s }, { dt })" % lua_num(gain)
    if "forward" in method:
        c.state("s[%d] = { v = %s }" % (c.id, clamp(lua_arr(ic))))
        c.set(["S.v"])
        c.update("S.v = %s" % clamp("rt.add(S.v, rt.mul(%s, %s))" % (kdt, u)))
    elif "backward" in method:
        c.state("s[%d] = { v = %s }" % (c.id, clamp(lua_arr(ic))))
        expr = clamp("rt.add(S.v, rt.mul(%s, %s))" % (kdt, u))
        c.set([expr])
        c.update("S.v = %s" % expr)
    elif "trapezoidal" in method:
        zeros = "rt.zeros(%d)" % max(len(ic), 1)
        c.state("s[%d] = { v = %s, pu = %s }" % (c.id, clamp(lua_arr(ic)), zeros))
        kh = "rt.mul({ %s }, rt.mul({ 0.5 }, { dt }))" % lua_num(gain)
        expr = clamp("rt.add(S.v, rt.mul(%s, rt.add(%s, S.pu)))" % (kh, u))
        c.set([expr])
        c.update("S.v = %s" % expr)
        c.update("S.pu = %s" % u)
    else:
        raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                      "Integration method %r is not supported" % method)])


_discrete_integrator.dft = _disc_int_dft


def _disc_tf_dft(block: Block, env) -> bool:
    try:
        num = to_vector(coerce(block.params.get("Numerator", 1.0), env))
        return bool(num) and num[0] != 0.0
    except Exception:
        return True


def _disc_filter_dft(block: Block, env) -> bool:
    try:
        num = to_vector(coerce(block.params.get("Numerator", 1.0), env))
        return bool(num) and num[0] != 0.0
    except Exception:
        return True


def _disc_filter_impl(c: Ctx, delayed: bool):
    """Translate a discrete rational filter.

    ``delayed=False`` -> Discrete Filter:  y[k] = b0 u[k] + b1 u[k-1] + ... - a1 y[k-1] - ...
    ``delayed=True``  -> Discrete Transfer Fcn (Simulink R2024b, "Direct form II")
    which behaves like z^-1 * N(z)/D(z): its numerator taps read *delayed* inputs.
    """
    num = c.vec("Numerator", 1.0)
    den = c.vec("Denominator", 1.0)
    if not den or den[0] == 0.0:
        raise ParamError("%s (%s): denominator must start with a non-zero coefficient"
                         % (c.fb.path, c.block.block_type))
    a = [x / den[0] for x in den]
    b = [x / den[0] for x in num]
    nb, na = len(b), len(a)
    if nb > na:
        raise ParamError("%s (%s): improper discrete transfer function (%d numerator vs %d denominator coefficients) is not supported"
                         % (c.fb.path, c.block.block_type, nb, na))
    B = ([0.0] + b) if delayed else b
    u = c.ins[0]
    n_u = len(B) - 1      # number of delayed input taps u[k-1] .. u[k-n_u]
    n_y = na - 1          # number of past outputs y[k-1] .. y[k-n_y]

    fields = []
    for j in range(1, n_u + 1):
        fields.append("u%d = { 0.0 }" % j)
    for i in range(1, n_y + 1):
        fields.append("y%d = { 0.0 }" % i)
    c.state("s[%d] = { %s }" % (c.id, ", ".join(fields) if fields else "b0 = true"))

    terms = []
    if B[0] != 0.0:
        terms.append("rt.mul({ %s }, %s)" % (lua_num(B[0]), u))
    for j in range(1, n_u + 1):
        if B[j] != 0.0:
            terms.append("rt.mul({ %s }, S.u%d)" % (lua_num(B[j]), j))
    for i in range(1, n_y + 1):
        if a[i] != 0.0:
            terms.append("rt.mul({ %s }, S.y%d)" % (lua_num(-a[i]), i))
    if not terms:
        # zero filter: keep the signal width by scaling a zero-history state
        terms = ["rt.mul({ 0.0 }, S.u1)" if n_u > 0 else "rt.mul({ 0.0 }, %s)" % u]
    expr = terms[0]
    for t in terms[1:]:
        expr = "rt.add(%s, %s)" % (expr, t)
    y_expr = expr
    c.set([y_expr])

    c.update("local ynew = %s" % y_expr)
    for j in range(n_u, 1, -1):
        c.update("S.u%d = S.u%d" % (j, j - 1))
    if n_u > 0:
        c.update("S.u1 = %s" % u)
    for i in range(n_y, 1, -1):
        c.update("S.y%d = S.y%d" % (i, i - 1))
    if n_y > 0:
        c.update("S.y1 = ynew")


@_spec("DiscreteTransferFcn", "Discrete Transfer Fcn")
def _discrete_transfer_fcn(c: Ctx):
    _disc_filter_impl(c, delayed=True)


@_spec("DiscreteFilter", "Discrete Filter")
def _discrete_filter(c: Ctx):
    _disc_filter_impl(c, delayed=False)


_discrete_transfer_fcn.dft = False
_discrete_filter.dft = _disc_filter_dft


@_spec("Discrete Derivative", "DiscreteDerivative")
def _discrete_derivative(c: Ctx):
    gain = c.num("gainval", 1.0)
    ic = c.vec("ICPrevScaledInput", 0.0)
    c.state("s[%d] = { prev = %s }" % (c.id, lua_arr(ic)))
    scaled = "rt.mul({ %s }, %s)" % (lua_num(gain), c.ins[0])
    expr = "rt.div(rt.sub(%s, S.prev), { dt })" % scaled
    if c.flag("DoSatur", False):
        omin = c.vec("OutMin", float("-inf"))
        omax = c.vec("OutMax", float("inf"))
        expr = "rt.sat(%s, %s, %s)" % (expr, lua_arr(omin), lua_arr(omax))
    c.set([expr])
    c.update("S.prev = %s" % scaled)


# ----------------------------------------------------------------------------
# data stores (Data Store Memory / Read / Write)
# ----------------------------------------------------------------------------

def _store_read_expr(c: Ctx) -> str:
    ref = c.fb.store
    if ref is None:
        raise ParamError("%s (%s): data store binding missing" % (c.fb.path, c.block.block_type))
    kind, target = ref
    if kind == "local":
        return "s[%d].v" % target
    lit = lua_str(target)
    # External global data store: passed in by the caller through the ``g`` table.
    return "(g[%s] ~= nil and rt.sig(g[%s]) or rt.ZERO)" % (lit, lit)


@_spec("DataStoreRead")
def _datastore_read(c: Ctx):
    c.set([_store_read_expr(c)])


@_spec("DataStoreWrite")
def _datastore_write(c: Ctx):
    ref = c.fb.store
    if ref is None:
        raise ParamError("%s (%s): data store binding missing" % (c.fb.path, c.block.block_type))
    kind, target = ref
    mode = getattr(c.gen, "store_modes", {}).get(ref, "write_first")
    u = c.ins[0]
    if kind == "local":
        stmt = "s[%d].v = %s" % (target, u)
    else:
        stmt = "g[%s] = rt.copy(%s)" % (lua_str(target), u)
    if mode == "read_first":
        # read-modify-write loops: reads see the old value, write at step end
        c.update(stmt)
    else:
        # default Simulink ordering: the write happens before same-step reads
        c.emit(stmt)
    c.set(["rt.ZERO"])   # Data Store Write has no output port


# ----------------------------------------------------------------------------
# continuous-time blocks (forward Euler with step dt)
# ----------------------------------------------------------------------------

@_spec("Integrator", dft=False)
def _integrator(c: Ctx):
    ic = c.vec("InitialCondition", 0.0)
    limit = c.flag("LimitOutput", False)
    hi = c.vec("UpperSaturationLimit", float("inf"))
    lo = c.vec("LowerSaturationLimit", float("-inf"))

    def clamp(expr: str) -> str:
        if not limit:
            return expr
        return "rt.sat(%s, %s, %s)" % (expr, lua_arr(lo), lua_arr(hi))

    # note: the Integrator block defines the wall-clock expression "dt" at runtime
    c.state("s[%d] = { v = %s }" % (c.id, clamp(lua_arr(ic))))
    c.set(["S.v"])
    # continuous integrators are integrated with the *solver step*, not the
    # block sample time; the code generator exposes it as `dt`
    c.update("S.v = %s" % clamp("rt.add(S.v, rt.mul({ dt }, %s))" % c.ins[0]))


@_spec("Derivative")
def _derivative(c: Ctx):
    c.state("s[%d] = { v = { 0.0 }, first = true }" % c.id)
    c.set(["(S.first and rt.ZERO) or rt.div(rt.sub(%s, S.v), { dt })" % c.ins[0]])
    c.update("S.v = %s" % c.ins[0])
    c.update("S.first = false")


def _tf_coefficients(c: Ctx):
    num = c.vec("Numerator", 1.0)
    den = c.vec("Denominator", [1.0, 1.0])
    if not den or den[0] == 0.0:
        raise ParamError("%s (TransferFcn): denominator must start with a non-zero coefficient" % c.fb.path)
    n = len(den) - 1
    a0 = den[0]
    if len(num) > n + 1:
        raise ParamError("%s (TransferFcn): improper transfer function (%d numerator vs %d denominator coefficients) is not supported"
                         % (c.fb.path, len(num), len(den)))
    d = [x / a0 for x in den]
    b = [0.0] * (n + 1 - len(num)) + [x / a0 for x in num]
    D = b[0]
    r = [b[k] - D * d[k] for k in range(1, n + 1)]
    # C = [r_n, r_{n-1}, ..., r_1] (1-indexed C[i] = r[n - i])
    Cc = [r[n - i] for i in range(1, n + 1)]
    return n, d, D, Cc


def _tf_dft(block: Block, env) -> bool:
    try:
        num = to_vector(coerce(block.params.get("Numerator", 1.0), env))
        den = to_vector(coerce(block.params.get("Denominator", [1.0, 1.0]), env))
        if len(den) == 0:
            return True
        n = len(den) - 1
        b = [0.0] * (n + 1 - len(num)) + list(num)
        return b[0] != 0.0
    except Exception:
        return True


@_spec("TransferFcn", "Transfer Fcn")
def _transfer_fcn(c: Ctx):
    n, d, D, Cc = _tf_coefficients(c)
    u = c.ins[0]
    if n == 0:
        c.set(["rt.mul({ %s }, %s)" % (lua_num(D), u)])
        return
    c.state("s[%d] = { %s }" % (c.id, ", ".join("x%d = { 0.0 }" % i for i in range(1, n + 1))))

    # output: y = D*u + C1 x1 + ... + Cn xn
    parts = []
    if abs(D) > 0.0:
        parts.append("rt.mul({ %s }, %s)" % (lua_num(D), u))
    for i in range(1, n + 1):
        if Cc[i - 1] != 0.0:
            parts.append("rt.mul({ %s }, S.x%d)" % (lua_num(Cc[i - 1]), i))
    if not parts:
        raise ParamError("%s (TransferFcn): zero transfer function is not supported" % c.fb.path)
    c.set([c.fold_add(parts)])

    # Euler update of controllable canonical form:
    #   x1' = x2, ..., x_{n-1}' = xn, xn' = u - d1 xn - d2 x_{n-1} - ... - dn x1
    derivs = []
    for i in range(1, n):
        derivs.append("S.x%d" % (i + 1))
    dn_expr = u
    for j in range(1, n + 1):
        coeff = -d[n + 1 - j]
        if coeff != 0.0:
            dn_expr = "rt.add(%s, rt.mul({ %s }, S.x%d))" % (dn_expr, lua_num(coeff), j)
    derivs.append(dn_expr)
    for i in range(1, n + 1):
        c.update("local nx%d = rt.add(S.x%d, rt.mul({ dt }, %s))" % (i, i, derivs[i - 1]))
    for i in range(1, n + 1):
        c.update("S.x%d = nx%d" % (i, i))


_transfer_fcn.dft = _tf_dft


def _state_space_matrices(c: Ctx):
    A = c.mat("A")
    B = c.mat("B")
    C = c.mat("C")
    D = c.mat("D")
    if A.shape[0] != A.shape[1]:
        raise ParamError("%s (StateSpace): A must be square, got %dx%d" % (c.fb.path, *A.shape))
    n = A.shape[0]
    if B.shape[0] != n:
        raise ParamError("%s (StateSpace): B must have %d rows, got %d" % (c.fb.path, n, B.shape[0]))
    m = B.shape[1]
    if C.shape[1] != n:
        raise ParamError("%s (StateSpace): C must have %d columns, got %d" % (c.fb.path, n, C.shape[1]))
    p = C.shape[0]
    if D.shape != (p, m):
        raise ParamError("%s (StateSpace): D must be %dx%d, got %dx%d" % (c.fb.path, p, m, *D.shape))
    if m != len(c.ins):
        raise ParamError("%s (StateSpace): B has %d columns but the block has %d input ports"
                         % (c.fb.path, m, len(c.ins)))
    return A, B, C, D, n, m, p


def _ss_dft(block: Block, env) -> bool:
    try:
        D = to_matrix(coerce(block.params.get("D", 0.0), env))
        return any(abs(x) > 0.0 for x in D.flat())
    except Exception:
        return True


@_spec("StateSpace", "State-Space")
def _state_space(c: Ctx):
    A, B, C, D, n, m, p = _state_space_matrices(c)
    ins = [c.ins[k] for k in range(m)]
    ic_raw = c.raw("InitialCondition")
    if ic_raw is None:
        ic_raw = c.raw("X0")
    ic = c.vec("InitialCondition", 0.0) if ic_raw is not None else None
    if ic is not None and len(ic) not in (1, n):
        raise ParamError("%s (StateSpace): initial condition vector must have %d elements, got %d"
                         % (c.fb.path, n, len(ic)))

    if n > 0:
        fields = []
        for j in range(n):
            v = ic[0] if (ic is not None and len(ic) == 1) else (ic[j] if ic is not None else 0.0)
            fields.append("x%d = %s" % (j + 1, lua_arr([v])))
        c.state("s[%d] = { %s }" % (c.id, ", ".join(fields)))

    # outputs: y_r = sum_k D[r][k] u_k + sum_j C[r][j] x_j
    rows = []
    for r in range(p):
        parts = []
        for j in range(n):
            cj = C.rows[r][j]
            if cj != 0.0:
                parts.append("rt.mul({ %s }, S.x%d)" % (lua_num(cj), j + 1))
        for k in range(m):
            dk = D.rows[r][k]
            if dk != 0.0:
                parts.append("rt.mul({ %s }, %s)" % (lua_num(dk), ins[k]))
        if not parts:
            parts = ["rt.mul({ 0.0 }, %s)" % (ins[0] if m else "{ 0.0 }")]
        rows.append(c.fold_add(parts))
    if p == 1:
        c.set([rows[0]])
    else:
        c.set(["rt.mux(%s)" % ", ".join(rows)])

    # Euler state update: x_j += dt * (sum_i A[j][i] x_i + sum_k B[j][k] u_k)
    if n > 0:
        for j in range(n):
            terms = []
            for i in range(n):
                aij = A.rows[j][i]
                if aij != 0.0:
                    terms.append("rt.mul({ %s }, S.x%d)" % (lua_num(aij), i + 1))
            for k in range(m):
                bjk = B.rows[j][k]
                if bjk != 0.0:
                    terms.append("rt.mul({ %s }, %s)" % (lua_num(bjk), ins[k]))
            if terms:
                d_expr = c.fold_add(terms)
                c.update("local nx%d = rt.add(S.x%d, rt.mul({ dt }, %s))" % (j + 1, j + 1, d_expr))
            else:
                c.update("local nx%d = S.x%d" % (j + 1, j + 1))
        for j in range(n):
            c.update("S.x%d = nx%d" % (j + 1, j + 1))


_state_space.dft = _ss_dft


@_spec("PID Controller", "PIDController", "PID", "PID 1dof")
def _pid(c: Ctx):
    ctrl = c.str("Controller", "PID").strip().upper()
    form = c.str("Form", "Parallel").strip().lower()
    if form != "parallel":
        raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                      "PID form %r is not supported (only Parallel is implemented)" % form)])
    use_p = "P" in ctrl
    use_i = "I" in ctrl
    use_d = "D" in ctrl
    P = c.num("P", 1.0) if use_p else 0.0
    I = c.num("I", 1.0) if use_i else 0.0
    D = c.num("D", 0.0) if use_d else 0.0
    N = c.num("N", 100.0)
    u = c.ins[0]

    fields = []
    if use_i:
        fields.append("xi = { 0.0 }")
    if use_d:
        fields.append("xf = { 0.0 }")
        fields.append("prev = { 0.0 }")
        fields.append("first = true")
    c.state("s[%d] = { %s }" % (c.id, ", ".join(fields)))

    parts = []
    if use_p and P != 0.0:
        parts.append("rt.mul({ %s }, %s)" % (lua_num(P), u))
    if use_i and I != 0.0:
        parts.append("rt.mul({ %s }, S.xi)" % lua_num(I))
    if use_d and D != 0.0:
        if math.isfinite(N) and N > 0.0:
            parts.append("rt.mul({ %s }, rt.sub(%s, S.xf))" % (lua_num(D * N), u))
        else:
            parts.append("rt.sel(S.first and 1 or 0, rt.ZERO, rt.mul({ %s }, rt.div(rt.sub(%s, S.prev), { dt })))"
                         % (lua_num(D), u))
    if not parts:
        parts = ["rt.mul({ 0.0 }, %s)" % u]
    c.set([c.fold_add(parts)])

    if use_i:
        c.update("S.xi = rt.add(S.xi, rt.mul({ dt }, %s))" % u)
    if use_d:
        if math.isfinite(N) and N > 0.0:
            c.update("S.xf = rt.add(S.xf, rt.mul({ dt }, rt.mul({ %s }, rt.sub(%s, S.xf))))" % (lua_num(N), u))
        else:
            c.update("S.prev = %s" % u)
            c.update("S.first = false")


# ----------------------------------------------------------------------------
# rate limiter / lookup tables
# ----------------------------------------------------------------------------

@_spec("RateLimiter", "Rate Limiter")
def _rate_limiter(c: Ctx):
    rising = c.vec("RisingSlewLimit", 1.0)
    falling = c.vec("FallingSlewLimit", -1.0)
    init = c.vec("InitialCondition", 0.0)
    u = c.ins[0]
    c.state("s[%d] = { v = %s, first = true }" % (c.id, lua_arr(init)))
    rl = ("rt.add(S.v, rt.sat(rt.sub(%s, S.v), rt.mul(%s, { dt }), rt.mul(%s, { dt })))"
          % (u, lua_arr(falling), lua_arr(rising)))
    # like Simulink, the first output passes the input through un-limited
    expr = "rt.sel(S.first and 1 or 0, %s, %s)" % (u, rl)
    c.set([expr])
    c.update("S.v = %s" % expr)
    c.update("S.first = false")


def _lookup_call(c: Ctx, vals: List[float], bp: List[float], mode: str, extrap: str):
    if not bp or not vals:
        raise ParamError("%s (%s): lookup table or breakpoints are empty"
                         % (c.fb.path, c.block.block_type))
    c.set(["rt.lookup(%s, %s, %s, %s, %s)"
           % (lua_arr(vals), lua_arr(bp), c.ins[0], lua_str(mode), lua_str(extrap))])


@_spec("Lookup_n-D", "Lookup-n-D", "Lookup Table", "LookupTable")
def _lookup_nd(c: Ctx):
    dims = int(round(c.num("NumberOfTableDimensions", 1.0)))
    if dims != 1:
        raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                      "only 1-D lookup tables are supported (block has %d dimensions)" % dims)])
    vals = c.vec("Table")
    bp = c.vec("BreakpointsForDimension1")
    interp = c.str("InterpMethod", "Linear point-slope").strip().lower()
    extrap_s = c.str("ExtrapMethod", "Linear").strip().lower()
    if "nearest" in interp:
        mode = "nearest"
    elif "linear" in interp:
        mode = "linear"
    elif "flat" in interp:
        mode = "below"
    else:
        raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                      "interpolation method %r is not supported" % interp)])
    extrap = "linear" if "linear" in extrap_s else "clip"
    _lookup_call(c, vals, bp, mode, extrap)


@_spec("Lookup")
def _lookup_legacy(c: Ctx):
    vals = c.vec("Table")
    bp_raw = c.raw("InputValues")
    if bp_raw is None:
        bp_raw = c.raw("BreakpointsForDimension1")
    if bp_raw is None:
        raise ParamError("%s (Lookup): missing 'InputValues' (breakpoints)" % c.fb.path)
    bp = c.vec("InputValues") if c.has("InputValues") else c.vec("BreakpointsForDimension1")
    meth = c.str("LookupMeth", "Interpolation-Extrapolation").strip().lower()
    if "extrap" in meth:
        mode, extrap = "linear", "linear"
    elif "end values" in meth:
        mode, extrap = "linear", "clip"
    elif "nearest" in meth:
        mode, extrap = "nearest", "clip"
    elif "below" in meth:
        mode, extrap = "below", "clip"
    elif "above" in meth:
        mode, extrap = "above", "clip"
    else:
        raise UnsupportedBlockError([(c.fb.path, c.block.block_type,
                                      "lookup method %r is not supported" % meth)])
    _lookup_call(c, vals, bp, mode, extrap)


# ----------------------------------------------------------------------------
# feedthrough lookup
# ----------------------------------------------------------------------------

@_spec("GatedHold")
def _gated_hold(c: Ctx):
    """Internal block on outputs of Enabled Subsystems (created by the netlist).

    While the subsystem is enabled it passes its input through; the code
    generator keeps the previous output while the Enable signal is <= 0.
    """
    c.set([c.ins[0]])


@_spec("WhileIterCount")
def _while_iter_count(c: Ctx):
    """Internal block: current iteration number of the enclosing While region."""
    c.set(["{ %s }" % c.block.params.get("Var", "0")])


def direct_feedthrough(block: Block, env: Optional[Dict[str, Any]] = None) -> bool:
    """True when the block's *current* output depends on its *current* input."""
    fn = SPECS.get(block.block_type)
    if fn is None:
        return True
    d = getattr(fn, "dft", True)
    if callable(d):
        try:
            return bool(d(block, env or {}))
        except Exception:
            return True
    return bool(d)
