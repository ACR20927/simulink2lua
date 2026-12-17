"""Evaluate the small subset of MATLAB expressions that appear in Simulink
block parameters, e.g. ``2*pi``, ``[1 2; 3 4]``, ``1e-3``, ``[-1, 0]``.

Only real numeric scalars / matrices and a handful of builtin functions are
supported.  Anything else raises :class:`ExprError` with an actionable message.
"""
from __future__ import annotations

import math
import re
from typing import Any, Dict, List, Optional

__all__ = [
    "ExprError", "Mat", "parse", "coerce", "to_scalar", "to_vector", "to_matrix",
    "is_scalar", "evaluate",
]


class ExprError(ValueError):
    """A parameter expression could not be evaluated."""


class Mat:
    """A dense real matrix (rows of floats).  Empty matrices are allowed."""

    __slots__ = ("rows",)

    def __init__(self, rows: List[List[float]]):
        if rows:
            width = len(rows[0])
            for r in rows:
                if len(r) != width:
                    raise ExprError("matrix rows have different lengths")
            self.rows = [[float(v) for v in r] for r in rows]
        else:
            self.rows = []

    @property
    def shape(self):
        if not self.rows:
            return (0, 0)
        return (len(self.rows), len(self.rows[0]))

    def flat(self) -> List[float]:
        return [v for row in self.rows for v in row]

    def __repr__(self):
        return "Mat(%r)" % (self.rows,)


# ----------------------------------------------------------------------------
# tokenizer
# ----------------------------------------------------------------------------

_TOKEN_RE = re.compile(r"""
    (?P<ws>[ \t\r\n]+)
  | (?P<num>(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)
  | (?P<name>[A-Za-z_][A-Za-z_0-9]*)
  | (?P<op>\.\*|\./|\.\^|\.'|[-+*/^(),;'\[\]])
""", re.VERBOSE)


class _Tok:
    __slots__ = ("kind", "text", "ws")

    def __init__(self, kind, text, ws):
        self.kind = kind
        self.text = text
        self.ws = ws  # whitespace directly before this token?


def _tokenize(src: str) -> List[_Tok]:
    toks: List[_Tok] = []
    pos = 0
    ws = False
    n = len(src)
    while pos < n:
        m = _TOKEN_RE.match(src, pos)
        if not m:
            raise ExprError("unexpected character %r in %r" % (src[pos], src))
        pos = m.end()
        kind = m.lastgroup
        text = m.group()
        if kind == "ws":
            ws = True
            continue
        toks.append(_Tok(kind, text, ws))
        ws = False
    return toks


# ----------------------------------------------------------------------------
# numeric helpers (MATLAB semantics, never raise on inf/nan)
# ----------------------------------------------------------------------------

def _safe_div(x, y):
    if y == 0:
        if x == 0 or x != x:
            return float("nan")
        return float("inf") if x > 0 else float("-inf")
    return x / y


def _safe_pow(x, y):
    try:
        return math.pow(x, y)
    except OverflowError:
        if x < 0 and float(y).is_integer() and int(y) % 2 == 1:
            return float("-inf")
        return float("inf")
    except ValueError:
        if x == 0 and y < 0:
            return float("inf")
        return float("nan")


def _round_half_away(x):
    if x >= 0:
        return math.floor(x + 0.5)
    return -math.floor(-x + 0.5)


def _trunc(x):
    return math.floor(x) if x >= 0 else math.ceil(x)


def _sign(x):
    if x > 0:
        return 1.0
    if x < 0:
        return -1.0
    return 0.0


def _mod(x, y):
    if y == 0:
        return x
    return x - math.floor(x / y) * y


def _rem(x, y):
    if y == 0:
        return float("nan")
    return math.fmod(x, y)


def _min2(x, y):
    if x != x or y != y:
        return float("nan")
    return x if x <= y else y


def _max2(x, y):
    if x != x or y != y:
        return float("nan")
    return x if x >= y else y


def _as_mat(v) -> Mat:
    return v if isinstance(v, Mat) else Mat([[v]])


def _elemwise2(a, b, fn, opname="$"):
    """Apply fn elementwise with MATLAB scalar expansion."""
    if not isinstance(a, Mat) and not isinstance(b, Mat):
        return fn(a, b)
    A = _as_mat(a)
    B = _as_mat(b)
    ra, ca = A.shape
    rb, cb = B.shape
    if not (ra == rb or ra == 1 or rb == 1):
        raise ExprError("matrix dimensions do not agree for '%s' (%dx%d vs %dx%d)"
                        % (opname, ra, ca, rb, cb))
    if not (ca == cb or ca == 1 or cb == 1):
        raise ExprError("matrix dimensions do not agree for '%s' (%dx%d vs %dx%d)"
                        % (opname, ra, ca, rb, cb))
    rows = ra if rb == 1 else (rb if ra == 1 else ra)
    cols = ca if cb == 1 else (cb if ca == 1 else ca)
    out = []
    for i in range(rows):
        row = []
        for j in range(cols):
            x = A.rows[0 if ra == 1 else i][0 if ca == 1 else j]
            y = B.rows[0 if rb == 1 else i][0 if cb == 1 else j]
            row.append(fn(x, y))
        out.append(row)
    return Mat(out)


def _mat_add(a, b):
    if not isinstance(a, Mat) and not isinstance(b, Mat):
        return a + b
    return _elemwise2(a, b, lambda x, y: x + y, "+")


def _mat_sub(a, b):
    if not isinstance(a, Mat) and not isinstance(b, Mat):
        return a - b
    return _elemwise2(a, b, lambda x, y: x - y, "-")


def _mat_mul(a, b):
    if not isinstance(a, Mat) and not isinstance(b, Mat):
        return a * b
    if isinstance(a, Mat) and not isinstance(b, Mat):
        return _elemwise2(a, b, lambda x, y: x * y, "*")
    if not isinstance(a, Mat) and isinstance(b, Mat):
        return _elemwise2(a, b, lambda x, y: x * y, "*")
    ra, ca = a.shape
    rb, cb = b.shape
    if ca != rb:
        raise ExprError("inner matrix dimensions do not agree (%dx%d * %dx%d)"
                        % (ra, ca, rb, cb))
    out = []
    for i in range(ra):
        row = []
        for j in range(cb):
            s = 0.0
            for k in range(ca):
                s += a.rows[i][k] * b.rows[k][j]
            row.append(s)
        out.append(row)
    return Mat(out)


def _mat_div(a, b):
    if not isinstance(a, Mat) and not isinstance(b, Mat):
        return _safe_div(a, b)
    if isinstance(a, Mat) and not isinstance(b, Mat):
        if b == 0:
            raise ExprError("division of a matrix by zero")
        return _elemwise2(a, b, lambda x, y: x / y, "/")
    raise ExprError("matrix right division '/' is not supported; use './' for element-wise division")


def _apply1(fn, a):
    if isinstance(a, Mat):
        return Mat([[fn(x) for x in row] for row in a.rows])
    return fn(a)


def _apply2(fn, a, b, name):
    return _elemwise2(a, b, fn, name)


def _reduce(v, fn):
    if isinstance(v, Mat):
        vals = v.flat()
        if not vals:
            raise ExprError("cannot reduce an empty matrix")
        r = vals[0]
        for x in vals[1:]:
            r = fn(r, x)
        return r
    return v


def _fn_zeros(*args):
    dims = [int(round(to_scalar(a))) for a in args] or [1]
    n = dims[0]
    m = dims[1] if len(dims) > 1 else n
    return Mat([[0.0] * m for _ in range(n)])


def _fn_ones(*args):
    dims = [int(round(to_scalar(a))) for a in args] or [1]
    n = dims[0]
    m = dims[1] if len(dims) > 1 else n
    return Mat([[1.0] * m for _ in range(n)])


def _fn_eye(*args):
    dims = [int(round(to_scalar(a))) for a in args] or [1]
    n = dims[0]
    m = dims[1] if len(dims) > 1 else n
    return Mat([[1.0 if i == j else 0.0 for j in range(m)] for i in range(n)])


_FUNCS = {
    # one-argument functions
    "sqrt": lambda args: _apply1(math.sqrt, _one("sqrt", args)),
    "exp": lambda args: _apply1(math.exp, _one("exp", args)),
    "log": lambda args: _apply1(lambda x: math.log(x) if x > 0 else (float("-inf") if x == 0 else float("nan")), _one("log", args)),
    "log10": lambda args: _apply1(lambda x: math.log10(x) if x > 0 else (float("-inf") if x == 0 else float("nan")), _one("log10", args)),
    "log2": lambda args: _apply1(lambda x: math.log2(x) if x > 0 else (float("-inf") if x == 0 else float("nan")), _one("log2", args)),
    "sin": lambda args: _apply1(math.sin, _one("sin", args)),
    "cos": lambda args: _apply1(math.cos, _one("cos", args)),
    "tan": lambda args: _apply1(math.tan, _one("tan", args)),
    "asin": lambda args: _apply1(math.asin, _one("asin", args)),
    "acos": lambda args: _apply1(math.acos, _one("acos", args)),
    "atan": lambda args: _apply1(math.atan, _one("atan", args)),
    "sinh": lambda args: _apply1(math.sinh, _one("sinh", args)),
    "cosh": lambda args: _apply1(math.cosh, _one("cosh", args)),
    "tanh": lambda args: _apply1(math.tanh, _one("tanh", args)),
    "asinh": lambda args: _apply1(math.asinh, _one("asinh", args)),
    "acosh": lambda args: _apply1(math.acosh, _one("acosh", args)),
    "atanh": lambda args: _apply1(math.atanh, _one("atanh", args)),
    "abs": lambda args: _apply1(abs, _one("abs", args)),
    "floor": lambda args: _apply1(lambda x: float(math.floor(x)), _one("floor", args)),
    "ceil": lambda args: _apply1(lambda x: float(math.ceil(x)), _one("ceil", args)),
    "round": lambda args: _apply1(lambda x: float(_round_half_away(x)), _one("round", args)),
    "fix": lambda args: _apply1(lambda x: float(_trunc(x)), _one("fix", args)),
    "sign": lambda args: _apply1(_sign, _one("sign", args)),
    "real": lambda args: _one("real", args),
    "conj": lambda args: _one("conj", args),
    "double": lambda args: _one("double", args),
    "deg2rad": lambda args: _apply1(lambda x: x * math.pi / 180.0, _one("deg2rad", args)),
    "rad2deg": lambda args: _apply1(lambda x: x * 180.0 / math.pi, _one("rad2deg", args)),
    # two-argument functions
    "atan2": lambda args: _apply2(math.atan2, *_two("atan2", args), name="atan2"),
    "mod": lambda args: _apply2(_mod, *_two("mod", args), name="mod"),
    "rem": lambda args: _apply2(_rem, *_two("rem", args), name="rem"),
    "power": lambda args: _apply2(_safe_pow, *_two("power", args), name="power"),
    "hypot": lambda args: _apply2(math.hypot, *_two("hypot", args), name="hypot"),
    "min": lambda args: _reduce(args[0], _min2) if len(args) == 1 else _apply2(_min2, *_two("min", args), name="min"),
    "max": lambda args: _reduce(args[0], _max2) if len(args) == 1 else _apply2(_max2, *_two("max", args), name="max"),
    # array constructors
    "zeros": _fn_zeros,
    "ones": _fn_ones,
    "eye": _fn_eye,
}

_CONSTS = {
    "pi": math.pi,
    "inf": float("inf"),
    "Inf": float("inf"),
    "nan": float("nan"),
    "NaN": float("nan"),
    "eps": 2.220446049250313e-16,
    "true": 1.0,
    "false": 0.0,
}


def _one(name, args):
    if len(args) != 1:
        raise ExprError("%s() expects 1 argument, got %d" % (name, len(args)))
    return args[0]


def _two(name, args):
    if len(args) != 2:
        raise ExprError("%s() expects 2 arguments, got %d" % (name, len(args)))
    return args[0], args[1]


# ----------------------------------------------------------------------------
# parser
# ----------------------------------------------------------------------------

class _Parser:
    def __init__(self, src: str, env: Optional[Dict[str, Any]] = None):
        self.src = src
        self.toks = _tokenize(src)
        self.pos = 0
        self.env = env or {}
        self.in_matrix = 0

    # -- token helpers -------------------------------------------------------
    def peek(self) -> Optional[_Tok]:
        return self.toks[self.pos] if self.pos < len(self.toks) else None

    def peek2(self) -> Optional[_Tok]:
        return self.toks[self.pos + 1] if self.pos + 1 < len(self.toks) else None

    def advance(self) -> _Tok:
        tok = self.toks[self.pos]
        self.pos += 1
        return tok

    def expect(self, text: str):
        tok = self.peek()
        if tok is None or tok.text != text:
            got = "end of expression" if tok is None else repr(tok.text)
            raise ExprError("expected '%s' but found %s in %r" % (text, got, self.src))
        self.pos += 1

    # -- entry ---------------------------------------------------------------
    def parse(self):
        if not self.toks:
            raise ExprError("empty parameter expression")
        val = self.parse_expr()
        tok = self.peek()
        if tok is not None:
            raise ExprError("unexpected token %r in %r" % (tok.text, self.src))
        return val

    # -- grammar -------------------------------------------------------------
    def parse_expr(self):
        """additive level (+ -)"""
        val = self.parse_term()
        while True:
            tok = self.peek()
            if tok is None or tok.kind != "op" or tok.text not in ("+", "-"):
                break
            if self.in_matrix and tok.ws:
                # MATLAB rule: "[1 -2]" is two elements, "[1 - 2]" is subtraction
                nxt = self.peek2()
                if nxt is not None and not nxt.ws:
                    break
            self.advance()
            rhs = self.parse_term()
            if tok.text == "+":
                val = _mat_add(val, rhs)
            else:
                val = _mat_sub(val, rhs)
        return val

    def parse_term(self):
        """multiplicative level (* / .* ./)"""
        val = self.parse_unary()
        while True:
            tok = self.peek()
            if tok is None or tok.kind != "op" or tok.text not in ("*", "/", ".*", "./"):
                break
            self.advance()
            rhs = self.parse_unary()
            if tok.text == "*":
                val = _mat_mul(val, rhs)
            elif tok.text == "/":
                val = _mat_div(val, rhs)
            elif tok.text == ".*":
                val = _elemwise2(val, rhs, lambda x, y: x * y, ".*")
            else:
                val = _elemwise2(val, rhs, _safe_div, "./")
        return val

    def parse_unary(self):
        tok = self.peek()
        if tok is not None and tok.kind == "op" and tok.text in ("+", "-"):
            self.advance()
            val = self.parse_unary()
            if tok.text == "-":
                if isinstance(val, Mat):
                    val = Mat([[-x for x in row] for row in val.rows])
                else:
                    val = -val
            return val
        return self.parse_power()

    def parse_signed_operand(self):
        tok = self.peek()
        if tok is not None and tok.kind == "op" and tok.text in ("+", "-"):
            self.advance()
            val = self.parse_signed_operand()
            if tok.text == "-":
                if isinstance(val, Mat):
                    val = Mat([[-x for x in row] for row in val.rows])
                else:
                    val = -val
            return val
        return self.parse_postfix()

    def parse_power(self):
        """power level (^ .^), left associative like MATLAB"""
        base = self.parse_postfix()
        while True:
            tok = self.peek()
            if tok is None or tok.kind != "op" or tok.text not in ("^", ".^"):
                break
            self.advance()
            exp = self.parse_signed_operand()
            if tok.text == "^":
                if isinstance(base, Mat) or isinstance(exp, Mat):
                    if isinstance(base, Mat) and not isinstance(exp, Mat) and float(exp).is_integer() and abs(exp) <= 32:
                        r = Mat([[1.0]])
                        n = int(exp)
                        if n < 0:
                            raise ExprError("negative matrix power is not supported")
                        for _ in range(n):
                            r = _mat_mul(r, base)
                        base = r
                    else:
                        raise ExprError("matrix power '^' is not supported; use '.^'")
                else:
                    base = _safe_pow(base, exp)
            else:
                base = _elemwise2(base, exp, _safe_pow, ".^")
        return base

    def parse_postfix(self):
        val = self.parse_primary()
        while True:
            tok = self.peek()
            if tok is not None and tok.kind == "op" and tok.text in ("'", ".'"):
                self.advance()
                if not isinstance(val, Mat):
                    # transpose of a scalar is a no-op
                    continue
                rows, cols = val.shape
                if not rows:
                    continue
                val = Mat([[val.rows[r][c] for r in range(rows)] for c in range(cols)])
            else:
                break
        return val

    def parse_primary(self):
        tok = self.peek()
        if tok is None:
            raise ExprError("unexpected end of expression in %r" % self.src)
        if tok.kind == "num":
            self.advance()
            return float(tok.text)
        if tok.kind == "name":
            self.advance()
            nxt = self.peek()
            if nxt is not None and nxt.text == "(" and not nxt.ws:
                return self.parse_call(tok.text)
            return self.lookup(tok.text)
        if tok.text == "(":
            self.advance()
            saved = self.in_matrix
            self.in_matrix = 0
            val = self.parse_expr()
            self.in_matrix = saved
            self.expect(")")
            return val
        if tok.text == "[":
            self.advance()
            return self.parse_matrix()
        raise ExprError("unexpected token %r in %r" % (tok.text, self.src))

    def parse_call(self, name: str):
        self.expect("(")
        args = []
        saved = self.in_matrix
        self.in_matrix = 0
        tok = self.peek()
        if tok is not None and tok.text == ")":
            self.advance()
            self.in_matrix = saved
        else:
            while True:
                args.append(self.parse_expr())
                tok = self.peek()
                if tok is not None and tok.text == ",":
                    self.advance()
                    continue
                self.expect(")")
                break
            self.in_matrix = saved
        fn = _FUNCS.get(name)
        if fn is None:
            raise ExprError("unknown function %s() in %r" % (name, self.src))
        try:
            return fn(args)
        except ExprError:
            raise
        except (ValueError, OverflowError, ZeroDivisionError):
            return float("nan")

    def parse_matrix(self):
        self.in_matrix += 1
        rows: List[List[float]] = [[]]
        try:
            while True:
                tok = self.peek()
                if tok is None:
                    raise ExprError("unterminated '[' in %r" % self.src)
                if tok.text == "]":
                    self.advance()
                    break
                if tok.text == ";":
                    self.advance()
                    if not rows[-1]:
                        raise ExprError("empty matrix row in %r" % self.src)
                    rows.append([])
                    continue
                if tok.text == ",":
                    self.advance()
                    if not rows[-1]:
                        nxt = self.peek()
                        if nxt is None or nxt.text in ("]", ";"):
                            raise ExprError("unexpected ',' in %r" % self.src)
                    continue
                val = self.parse_expr()
                if isinstance(val, Mat):
                    rows[-1].extend(val.flat())
                else:
                    rows[-1].append(float(val))
        finally:
            self.in_matrix -= 1
        if len(rows) > 1 and not rows[-1]:
            rows.pop()  # tolerate a trailing ';'
        if len(rows) == 1 and not rows[0]:
            return Mat([])  # "[]"
        return Mat(rows)

    def lookup(self, name: str):
        if name in self.env:
            v = self.env[name]
            if isinstance(v, (Mat, float, int)):
                return float(v) if isinstance(v, int) else v
            raise ExprError("env value for %r has unsupported type" % name)
        if name in _CONSTS:
            return _CONSTS[name]
        if name in ("i", "j", "1i", "1j"):
            raise ExprError("complex numbers are not supported (symbol %r)" % name)
        raise ExprError("unknown symbol %r (define it with --define %s=<value> or resolve it in MATLAB)" % (name, name))


# ----------------------------------------------------------------------------
# public API
# ----------------------------------------------------------------------------

def parse(src: str, env: Optional[Dict[str, Any]] = None):
    """Parse a MATLAB expression string.  Returns float or :class:`Mat`."""
    return _Parser(src, env).parse()


def coerce(raw: Any, env: Optional[Dict[str, Any]] = None):
    """Convert a raw parsed parameter (from .mdl/.slx) into float or Mat."""
    if isinstance(raw, bool):
        return 1.0 if raw else 0.0
    if isinstance(raw, (int, float)):
        return float(raw)
    if isinstance(raw, str):
        return parse(raw.strip(), env)
    if isinstance(raw, (list, tuple)):
        if not raw:
            return Mat([])
        is_nested = any(isinstance(x, (list, tuple)) for x in raw)
        if not is_nested:
            return Mat([[_scalar_elem(x, env) for x in raw]])
        rows = []
        for r in raw:
            if isinstance(r, (list, tuple)):
                rows.append([_scalar_elem(x, env) for x in r])
            else:
                rows.append([_scalar_elem(r, env)])
        return Mat(rows)
    raise ExprError("unsupported parameter value %r" % (raw,))


def _scalar_elem(x, env):
    if isinstance(x, bool):
        return 1.0 if x else 0.0
    if isinstance(x, (int, float)):
        return float(x)
    if isinstance(x, str):
        return to_scalar(parse(x.strip(), env))
    raise ExprError("unsupported matrix element %r" % (x,))


def is_scalar(value) -> bool:
    return not isinstance(value, Mat)


def to_scalar(value, what: str = "value") -> float:
    if isinstance(value, Mat):
        flat = value.flat()
        if len(flat) == 1:
            return flat[0]
        raise ExprError("expected a scalar %s, got a %dx%d matrix" % ((what,) + value.shape))
    return float(value)


def to_vector(value, what: str = "value") -> List[float]:
    if isinstance(value, Mat):
        return value.flat()
    return [float(value)]


def to_matrix(value) -> Mat:
    return value if isinstance(value, Mat) else Mat([[float(value)]])


def evaluate(raw: Any, env: Optional[Dict[str, Any]] = None):
    """coerce + return (value)."""
    return coerce(raw, env)
