"""Tests for Enabled Subsystem semantics.

Verified against Simulink R2024b (ode1, dt = 0.01):
* the subsystem executes only while its Enable signal is strictly greater
  than zero (0 and negative values disable it),
* while disabled, outputs and internal states keep (hold) their last values,
* held outputs start at zero before the first enable,
* a direct Inport -> Outport wire is gated as well,
* Trigger ports and the "reset" variants are rejected with a clear error.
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
    return "\n".join(pad + ln for ln in text.splitlines())


def _sub(name, inner_blocks, inner_lines, ports="[2, 1]"):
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


def _pulse(**over):
    p = {"PulseType": '"Time based"', "Period": "0.1", "PulseWidth": "40",
         "PhaseDelay": "0.03", "SampleTime": "0.01"}
    p.update(over)
    return p


def _gain_sub(name, enable_extra=None, outport_extra=None):
    enable_extra = enable_extra or {}
    outport_extra = outport_extra or {}
    inner = [
        _blk("EnablePort", "Enable", **enable_extra),
        _blk("Inport", "In1", Port='"1"', Ports="[1, 1]"),
        _blk("Gain", "G", Gain='"2"', Ports="[1, 1]"),
        _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]", **outport_extra),
    ]
    lines = [_ln("In1", 1, "G", 1), _ln("G", 1, "Out1", 1)]
    return _sub(name, inner, lines)


def _hold_model():
    """Gain (output hold) + UnitDelay accumulator (state hold), pulse enabled."""
    acc_inner = [
        _blk("EnablePort", "Enable"),
        _blk("Inport", "In1", Port='"1"', Ports="[1, 1]"),
        _blk("Sum", "S", Inputs='"++"', Ports="[2, 1]"),
        _blk("UnitDelay", "UD", InitialCondition='"0"', Ports="[1, 1]"),
        _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]"),
    ]
    acc_lines = [
        _ln("In1", 1, "S", 1), _ln("UD", 1, "S", 2),
        _ln("S", 1, "UD", 1), _ln("UD", 1, "Out1", 1),
    ]
    blocks = [
        _blk("Constant", "U", Value='"1"'),
        _blk("PulseGenerator", "EN", **_pulse()),
        _gain_sub("ES"),
        _sub("ES2", acc_inner, acc_lines),
        _blk("Outport", "Y1", Port='"1"'),
        _blk("Outport", "Y2", Port='"2"'),
    ]
    lines = [
        _ln("U", 1, "ES", 1), _ln("EN", 1, "ES", 2),
        _ln("U", 1, "ES2", 1), _ln("EN", 1, "ES2", 2),
        _ln("ES", 1, "Y1", 1), _ln("ES2", 1, "Y2", 1),
    ]
    return _model("hold", blocks, lines)


def _load_text(text):
    fd, path = tempfile.mkstemp(suffix=".mdl")
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
        fh.write(text)
    return path


def _run(lua_source, times):
    lua = LuaRuntime(unpack_returned_tuples=True)
    module = lua.execute(lua_source)
    mdl = module.new(lua.table(dt=0.01))
    out = []
    for t in times:
        y = mdl.step(mdl, lua.table(), t)
        out.append([float(y[i][1]) for i in range(1, len(y) + 1)])
    return out


class TestEnabledSubsystem(unittest.TestCase):
    def _compile(self, text, **kw):
        path = _load_text(text)
        try:
            return compile_model(path, **kw)
        finally:
            os.remove(path)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_hold_matches_simulink_reference_trace(self):
        times = [round(0.01 * k, 2) for k in range(21)]
        lua = self._compile(_hold_model())
        got = _run(lua, times)
        # Simulink R2024b reference trace (tools/probe_enable.m):
        # enable high during 0.03..0.06, low again 0.07..0.12, high 0.13..0.16
        exp_y1 = [0.0] * 3 + [2.0] * 18                      # stateless gain: held
        exp_y2 = [0, 0, 0, 0, 1, 2, 3, 3, 3, 3, 3, 3, 3, 4, 5, 6, 7, 7, 7, 7, 7]
        for k, t in enumerate(times):
            self.assertAlmostEqual(got[k][0], exp_y1[k], places=12,
                                   msg="y1 differs at t=%.2f" % t)
            self.assertAlmostEqual(got[k][1], exp_y2[k], places=12,
                                   msg="y2 differs at t=%.2f" % t)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_enable_threshold_is_strictly_greater_than_zero(self):
        for value, expected in (("-1", 0.0), ("0", 0.0), ("1e-9", 2.0), ("0.5", 2.0)):
            blocks = [
                _blk("Constant", "U", Value='"1"'),
                _blk("Constant", "C", Value='"%s"' % value),
                _gain_sub("ES"),
                _blk("Outport", "Y", Port='"1"'),
            ]
            lines = [_ln("U", 1, "ES", 1), _ln("C", 1, "ES", 2), _ln("ES", 1, "Y", 1)]
            lua = self._compile(_model("thr", blocks, lines))
            y = _run(lua, [0.0, 0.01])
            self.assertAlmostEqual(y[-1][0], expected, places=12,
                                   msg="enable value %s" % value)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_direct_inport_outport_wire_is_held(self):
        passthrough = _sub("ES", [
            _blk("EnablePort", "Enable"),
            _blk("Inport", "In1", Port='"1"', Ports="[1, 1]"),
            _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]"),
        ], [_ln("In1", 1, "Out1", 1)])
        blocks = [
            _blk("Constant", "U", Value='"5"'),
            _blk("PulseGenerator", "EN", **_pulse()),
            passthrough,
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("U", 1, "ES", 1), _ln("EN", 1, "ES", 2), _ln("ES", 1, "Y", 1)]
        lua = self._compile(_model("pass", blocks, lines))
        got = [row[0] for row in _run(lua, [0.0, 0.02, 0.03, 0.06, 0.07, 0.12, 0.13, 0.20])]
        self.assertEqual(got, [0.0, 0.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_nested_enabled_subsystems_combine_guards(self):
        # outer ES (enabled by EN) contains an inner ES (enabled by EN2)
        inner = _sub("Inner", [
            _blk("EnablePort", "Enable"),
            _blk("Inport", "In1", Port='"1"', Ports="[1, 1]"),
            _blk("Gain", "G", Gain='"10"', Ports="[1, 1]"),
            _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]"),
        ], [_ln("In1", 1, "G", 1), _ln("G", 1, "Out1", 1)])
        outer = _sub("Outer", [
            _blk("EnablePort", "Enable"),
            _blk("Inport", "In1", Port='"1"', Ports="[1, 1]"),
            inner,
            _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]"),
        ], [_ln("In1", 1, "Inner", 1), _ln("In1", 1, "Inner", 2),
            _ln("Inner", 1, "Out1", 1)])
        blocks = [
            _blk("Constant", "U", Value='"1"'),
            _blk("PulseGenerator", "EN", **_pulse()),
            outer,
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("U", 1, "Outer", 1), _ln("EN", 1, "Outer", 2), _ln("Outer", 1, "Y", 1)]
        lua = self._compile(_model("nest", blocks, lines))
        got = [row[0] for row in _run(lua, [0.0, 0.03, 0.07, 0.13, 0.20])]
        self.assertEqual(got, [0.0, 10.0, 10.0, 10.0, 10.0])

    def test_trigger_port_is_rejected_clearly(self):
        trig = _sub("Trig", [
            _blk("TriggerPort", "Trigger"),
            _blk("Inport", "In1", Port='"1"', Ports="[1, 1]"),
            _blk("Gain", "G", Gain='"2"', Ports="[1, 1]"),
            _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]"),
        ], [_ln("In1", 1, "G", 1), _ln("G", 1, "Out1", 1)])
        blocks = [_blk("Constant", "U", Value='"1"'), trig, _blk("Outport", "Y", Port='"1"')]
        lines = [_ln("U", 1, "Trig", 1), _ln("U", 1, "Trig", 2), _ln("Trig", 1, "Y", 1)]
        with self.assertRaises(UnsupportedBlockError) as cm:
            self._compile(_model("trig", blocks, lines))
        msg = str(cm.exception)
        self.assertIn("TriggerPort", msg)
        self.assertIn("only Enabled Subsystems", msg)

    def test_reset_variants_are_rejected_clearly(self):
        blocks = [
            _blk("Constant", "U", Value='"1"'),
            _blk("Constant", "C", Value='"1"'),
            _gain_sub("ES", outport_extra={"OutputWhenDisabled": '"reset"'}),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("U", 1, "ES", 1), _ln("C", 1, "ES", 2), _ln("ES", 1, "Y", 1)]
        with self.assertRaises(UnsupportedBlockError) as cm:
            self._compile(_model("oreset", blocks, lines))
        self.assertIn("OutputWhenDisabled", str(cm.exception))

        blocks = [
            _blk("Constant", "U", Value='"1"'),
            _blk("Constant", "C", Value='"1"'),
            _gain_sub("ES", enable_extra={"StatesWhenEnabling": '"reset"'}),
            _blk("Outport", "Y", Port='"1"'),
        ]
        with self.assertRaises(UnsupportedBlockError) as cm:
            self._compile(_model("sreset", blocks, lines))
        self.assertIn("StatesWhenEnabling", str(cm.exception))

    def test_enabled_subsystem_as_root_scope_is_rejected(self):
        path = _load_text(_hold_model())
        try:
            with self.assertRaises(SimulinkLuaError) as cm:
                compile_model(path, subsystem="ES")
            self.assertIn("Enabled Subsystem", str(cm.exception))
        finally:
            os.remove(path)


if __name__ == "__main__":
    unittest.main(verbosity=2)
