"""Tests for While Iterator Subsystem semantics (verified against Simulink R2024b).

Semantics implemented (see tools/make_fixtures.m build_while):
* While body blocks execute repeatedly within one time step; blocks with
  states treat each iteration as one step (UnitDelay output = previous
  iteration input).
* `while` type: the body only runs when its IC input is non-zero.
* `do-while` type: the body always runs at least once per time step.
* Each iteration: compute outputs -> evaluate cond (true when != 0) ->
  update states; repeat while cond is true and iteration <= MaxIters.
* When the loop is skipped (IC = 0) outputs and states are held.
* ResetStates="reset" re-initialises body states at the start of each step.
"""
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from simulink2lua import compile_model  # noqa: E402
from simulink2lua.errors import SimulinkLuaError, UnsupportedBlockError  # noqa: E402

try:
    from lupa import LuaRuntime
    HAVE_LUA = True
except Exception:  # pragma: no cover
    HAVE_LUA = False


# ----------------------------------------------------------------------------
# tiny legacy .mdl builder
# ----------------------------------------------------------------------------
def _blk(btype, name, **params):
    out = ["Block {", "  BlockType %s" % btype, '  Name "%s"' % name]
    for k, v in params.items():
        out.append("  %s %s" % (k, v))
    out.append("}")
    return "\n".join(out)


def _ln(src, sp, dst, dp):
    return "\n".join([
        "Line {",
        '  SrcBlock "%s"' % src, "  SrcPort %d" % sp,
        '  DstBlock "%s"' % dst, "  DstPort %d" % dp,
        "}",
    ])


def _indent(text, n=2):
    pad = " " * n
    return "\n".join(pad + line for line in text.splitlines())


def _sub(name, inner_blocks, inner_lines, ports):
    inner = "\n".join(inner_blocks + inner_lines)
    return "\n".join([
        "Block {",
        "  BlockType SubSystem",
        '  Name "%s"' % name,
        "  Ports %s" % ports,
        "  System {",
        '    Name "%s"' % name,
        _indent(inner, 4),
        "  }",
        "}",
    ])


def _model(name, blocks, lines):
    body = "\n".join(blocks + lines)
    return "\n".join([
        "Model {",
        '  Name "%s"' % name,
        "  System {",
        '    Name "%s"' % name,
        _indent(body, 2),
        "  }",
        "}",
        "",
    ])


def _while_model(cond="bias", max_iters="10", loop="while", show_iter=False,
                 ic_const="1", reset_states="held", wire_ic=True, nested=False):
    inner = [
        _blk("Inport", "In1", Port='"1"', Ports="[1, 1]"),
        _blk("Inport", "IC", Port='"2"', Ports="[1, 1]"),
        _blk("WhileIterator", "While Iterator", Ports="[2, %d]" % (1 if show_iter else 0),
             MaxIters='"%s"' % max_iters, WhileBlockType='"%s"' % loop,
             ResetStates='"%s"' % reset_states,
             ShowIterationPort='"%s"' % ("on" if show_iter else "off")),
        _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]"),
        _blk("Sum", "S", Inputs='"++"', Ports="[2, 1]"),
        _blk("UnitDelay", "UD", InitialCondition='"0"', Ports="[1, 1]"),
    ]
    lines = [
        _ln("In1", 1, "S", 1), _ln("UD", 1, "S", 2),
        _ln("S", 1, "UD", 1), _ln("UD", 1, "Out1", 1),
    ]
    if cond == "bias":
        inner += [
            _blk("Gain", "Gn", Gain='"-1"', Ports="[1, 1]"),
            _blk("Bias", "B", Bias='"3"', Ports="[1, 1]"),
        ]
        lines += [_ln("UD", 1, "Gn", 1), _ln("Gn", 1, "B", 1), _ln("B", 1, "While Iterator", 1)]
    else:
        inner += [_blk("Constant", "C", Value='"%s"' % cond)]
        lines += [_ln("C", 1, "While Iterator", 1)]
    ws_ports = "[2, %d]" % (2 if show_iter else 1)
    if show_iter:
        inner += [_blk("Outport", "Out2", Port='"2"', Ports="[1, 1]")]
        lines += [_ln("While Iterator", 1, "Out2", 1)]
    if wire_ic:
        lines += [_ln("IC", 1, "While Iterator", 2)]
    body_sub = _sub("WS", inner, lines, ws_ports)

    if nested:
        outer_inner = [
            _blk("Inport", "O1", Port='"1"', Ports="[1, 1]"),
            _blk("Inport", "OIC", Port='"2"', Ports="[1, 1]"),
            _blk("WhileIterator", "Outer It", Ports="[2, 0]", MaxIters='"3"',
                 WhileBlockType='"while"'),
            _blk("Outport", "OOut", Port='"1"', Ports="[1, 1]"),
        ]
        outer_lines = [
            _ln("O1", 1, "Outer It", 1), _ln("OIC", 1, "Outer It", 2),
            _ln("O1", 1, "WS", 1), _ln("OIC", 1, "WS", 2),
            _ln("WS", 1, "OOut", 1),
        ]
        body_sub = _sub("WS", outer_inner + [body_sub], outer_lines, "[2, 1]")

    blocks = [
        _blk("Constant", "U", Value='"1"'),
        _blk("Constant", "IC", Value='"%s"' % ic_const),
        body_sub,
        _blk("Outport", "Y", Port='"1"'),
        _blk("Outport", "Y2", Port='"2"'),
    ]
    lines = [
        _ln("U", 1, "WS", 1), _ln("IC", 1, "WS", 2),
        _ln("WS", 1, "Y", 1),
    ]
    if show_iter:
        lines.append(_ln("WS", 2, "Y2", 1))
    else:
        blocks = [b for b in blocks if not (b.startswith("Block {") and 'Name "Y2"' in b)]
    return _model("wm", blocks, lines)


def _load_text(text):
    fd, path = tempfile.mkstemp(suffix=".mdl")
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
        fh.write(text)
    return path


def _compile(text, **kw):
    path = _load_text(text)
    try:
        return compile_model(path, **kw)
    finally:
        os.remove(path)


def _run(lua_source, times):
    lua = LuaRuntime(unpack_returned_tuples=True)
    module = lua.execute(lua_source)
    mdl = module.new(lua.table(dt=0.01))
    rows = []
    for t in times:
        y = mdl.step(mdl, lua.table(), t)
        rows.append([float(y[i][1]) for i in range(1, len(y) + 1)])
    return rows


TIMES = [round(0.01 * k, 2) for k in range(5)]


class TestWhileIterator(unittest.TestCase):
    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_bias_condition_and_iteration_port(self):
        # Simulink: y1 = [3, 13, 23, 33, 43], iteration count = 4 then 10
        lua = _compile(_while_model("bias", "10", "while", show_iter=True))
        rows = _run(lua, TIMES)
        self.assertEqual([r[0] for r in rows], [3.0, 13.0, 23.0, 33.0, 43.0])
        self.assertEqual([r[1] for r in rows], [4.0, 10.0, 10.0, 10.0, 10.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_cond_zero_runs_body_once_per_step(self):
        # Simulink trace: [0, 1, 2, 3, 4]
        lua = _compile(_while_model("0", "10", "while"))
        rows = _run(lua, TIMES)
        self.assertEqual([r[0] for r in rows], [0.0, 1.0, 2.0, 3.0, 4.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_do_while_runs_even_without_ic(self):
        # do-while ignores IC; cond=0 -> one iteration per step: [0, 1, 2, 3, 4]
        lua = _compile(_while_model("0", "3", "do-while", wire_ic=False))
        rows = _run(lua, TIMES)
        self.assertEqual([r[0] for r in rows], [0.0, 1.0, 2.0, 3.0, 4.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_ic_false_skips_loop_and_holds_output(self):
        lua = _compile(_while_model("bias", "10", "while", ic_const="0"))
        rows = _run(lua, TIMES)
        self.assertEqual([r[0] for r in rows], [0.0, 0.0, 0.0, 0.0, 0.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_reset_states_reinitialises_each_step(self):
        held = _compile(_while_model("1", "2", "while", reset_states="held"))
        rows = _run(held, TIMES)
        self.assertEqual([r[0] for r in rows], [1.0, 3.0, 5.0, 7.0, 9.0])
        reset = _compile(_while_model("1", "2", "while", reset_states="reset"))
        rows = _run(reset, TIMES)
        self.assertEqual([r[0] for r in rows], [1.0, 1.0, 1.0, 1.0, 1.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_max_iters_minus_one_means_no_explicit_limit(self):
        lua = _compile(_while_model("0", "-1", "while"))
        rows = _run(lua, TIMES[:2])
        self.assertEqual([r[0] for r in rows], [0.0, 1.0])

    def test_nested_while_rejected(self):
        with self.assertRaises(UnsupportedBlockError) as cm:
            _compile(_while_model("0", "3", "while", nested=True))
        self.assertIn("nested While Iterator", str(cm.exception))

    def test_while_as_root_scope_rejected(self):
        path = _load_text(_while_model())
        try:
            with self.assertRaises(SimulinkLuaError) as cm:
                compile_model(path, subsystem="WS")
            self.assertIn("While Iterator Subsystem", str(cm.exception))
        finally:
            os.remove(path)

    def test_missing_ic_raises(self):
        with self.assertRaises(SimulinkLuaError) as cm:
            _compile(_while_model("bias", "10", "while", wire_ic=False))
        self.assertIn("IC input port is not connected", str(cm.exception))

    def test_iteration_output_without_show_port_raises(self):
        # keep the wire from While Iterator output but disable the port
        text = _while_model("0", "3", "while", show_iter=True).replace(
            'ShowIterationPort "on"', 'ShowIterationPort "off"')
        with self.assertRaises(SimulinkLuaError) as cm:
            _compile(text)
        self.assertIn("Show iteration number port", str(cm.exception))

    def test_trigger_and_action_still_rejected(self):
        inner = [
            _blk("TriggerPort", "Trigger"),
            _blk("Inport", "In1", Port='"1"', Ports="[1, 1]"),
            _blk("Gain", "G", Gain='"2"', Ports="[1, 1]"),
            _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]"),
        ]
        sub = _sub("Trig", inner, [_ln("In1", 1, "G", 1), _ln("G", 1, "Out1", 1)], "[2, 1]")
        blocks = [_blk("Constant", "U", Value='"1"'), sub, _blk("Outport", "Y", Port='"1"')]
        lines = [_ln("U", 1, "Trig", 1), _ln("U", 1, "Trig", 2), _ln("Trig", 1, "Y", 1)]
        with self.assertRaises(UnsupportedBlockError) as cm:
            _compile(_model("trig", blocks, lines))
        self.assertIn("only Enabled Subsystems and While Iterator Subsystems", str(cm.exception))


if __name__ == "__main__":
    unittest.main(verbosity=2)
