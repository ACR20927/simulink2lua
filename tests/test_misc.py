"""Tests for Compare To Constant, Saturation Dynamic, Discrete Derivative and
Data Store blocks (including external global data stores passed as parameters).
"""
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from simulink2lua import compile_model  # noqa: E402
from simulink2lua.errors import SimulinkLuaError, UnsupportedBlockError  # noqa: E402

from _flat import HAVE_LUA, function_name, load, ports, vals  # noqa: E402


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


def _model(name, blocks, lines):
    body = "\n".join(blocks + lines)
    return "\n".join([
        "Model {", '  Name "%s"' % name, "  System {", '    Name "%s"' % name,
        "\n".join("  " + ln for ln in body.splitlines()), "  }", "}", "",
    ])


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


def _run(lua_source, times, globals_table=None, use_step_g=False):
    # Pure function: globals are trailing positional parameters.
    gvals = [globals_table[k] for k in sorted(globals_table)] if globals_table else []
    # Seed dt=0.01 on the first recorded step (matches old fixed-step tests).
    seed_t = (times[0] - 0.01) if times else None
    lua, fn = load(lua_source, seed_t=seed_t)
    rows = []
    for t in times:
        rows.append(vals(fn(t, *gvals)))
    return rows, lua, fn


TIMES = [round(0.01 * k, 2) for k in range(5)]


class TestSimpleBlocks(unittest.TestCase):
    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_eccalvar_constants_are_ignored(self):
        # calibration placeholders named ECCalVar* reference workspace symbols;
        # they are ignored (compiled as 0) instead of raising unknown symbol
        blocks = [
            _blk("Constant", "ECCalVar1", Value='"wz_meca_input"'),
            _blk("Constant", "ECCalVar12", Value='"[a b; c d]*k_cal"'),
            _blk("Sum", "S", Inputs='"++"', Ports="[2, 1]"),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("ECCalVar1", 1, "S", 1), _ln("ECCalVar12", 1, "S", 2),
                 _ln("S", 1, "Y", 1)]
        lua = _compile(_model("cal", blocks, lines))
        self.assertIn("ignored ECCalVar calibration constant", lua)
        rows, _, _ = _run(lua, [0.0, 0.01])
        self.assertEqual(rows, [[0.0], [0.0]])

    def test_other_constant_unknown_symbol_still_rejected(self):
        blocks = [
            _blk("Constant", "C", Value='"wz_meca_input"'),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("C", 1, "Y", 1)]
        with self.assertRaises(SimulinkLuaError) as cm:
            _compile(_model("cal2", blocks, lines))
        self.assertIn("unknown symbol", str(cm.exception))

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_compare_to_constant(self):
        # input U = 3; expected = (3 <op> const)
        for op, const, expected in ((">", "2", 1.0), (">", "5", 0.0),
                                    (">=", "3", 1.0), ("<", "3", 0.0),
                                    ("==", "3", 1.0), ("~=", "3", 0.0)):
            blocks = [
                _blk("Constant", "U", Value='"3"'),
                _blk("Compare To Constant", "C", relop='"%s"' % op,
                     const='"%s"' % const, OutDataTypeStr='"double"'),
                _blk("Outport", "Y", Port='"1"'),
            ]
            lines = [_ln("U", 1, "C", 1), _ln("C", 1, "Y", 1)]
            lua = _compile(_model("ctc", blocks, lines))
            rows, _, _ = _run(lua, [0.0])
            self.assertAlmostEqual(rows[0][0], expected, msg="op %s 3 vs %s" % (op, const))

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_saturation_dynamic_clamps_to_dynamic_limits(self):
        # port order (verified in Simulink): up -> 1, u -> 2, lo -> 3
        for u, up, lo, expected in (("5", "4", "-1", 4.0), ("-3", "4", "-1", -1.0),
                                    ("2", "4", "-1", 2.0)):
            blocks = [
                _blk("Constant", "U", Value='"%s"' % u),
                _blk("Constant", "UP", Value='"%s"' % up),
                _blk("Constant", "LO", Value='"%s"' % lo),
                _blk("Saturation Dynamic", "S"),
                _blk("Outport", "Y", Port='"1"'),
            ]
            lines = [_ln("UP", 1, "S", 1), _ln("U", 1, "S", 2), _ln("LO", 1, "S", 3),
                     _ln("S", 1, "Y", 1)]
            lua = _compile(_model("satd", blocks, lines))
            rows, _, _ = _run(lua, [0.0])
            self.assertAlmostEqual(rows[0][0], expected, msg="satd u=%s up=%s lo=%s" % (u, up, lo))

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_discrete_derivative_matches_simulink_step(self):
        # Simulink probe: step 0->1 at t=0.02, dt=0.01 -> [0, 0, 100, 0, 0, 0]
        blocks = [
            _blk("Step", "U", Time='"0.02"', Before='"0"', After='"1"'),
            _blk("Discrete Derivative", "D", gainval='"1.0"', ICPrevScaledInput='"0.0"'),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("U", 1, "D", 1), _ln("D", 1, "Y", 1)]
        lua = _compile(_model("dd", blocks, lines))
        rows, _, _ = _run(lua, [0.0, 0.01, 0.02, 0.03, 0.04, 0.05])
        self.assertEqual([r[0] for r in rows], [0.0, 0.0, 100.0, 0.0, 0.0, 0.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_discrete_derivative_gain_and_ic(self):
        # gainval 2, ICPrevScaledInput 1, constant input 2:
        # scaled = 4; first output = (4 - 1)/dt = 300; then (4-4)/dt = 0
        blocks = [
            _blk("Constant", "U", Value='"2"'),
            _blk("Discrete Derivative", "D", gainval='"2"', ICPrevScaledInput='"1"'),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("U", 1, "D", 1), _ln("D", 1, "Y", 1)]
        lua = _compile(_model("dd2", blocks, lines))
        rows, _, _ = _run(lua, [0.0, 0.01])
        self.assertEqual([r[0] for r in rows], [300.0, 0.0])


class TestDataStores(unittest.TestCase):
    def _store_model(self, extra_blocks=None, extra_lines=None):
        blocks = [
            _blk("Constant", "U", Value='"2"'),
            _blk("DataStoreMemory", "MEM", DataStoreName='"A"', InitialValue='"0"'),
            _blk("DataStoreWrite", "W", DataStoreName='"A"'),
            _blk("DataStoreRead", "R", DataStoreName='"A"'),
            _blk("Outport", "Y", Port='"1"'),
        ] + (extra_blocks or [])
        lines = [_ln("U", 1, "W", 1), _ln("R", 1, "Y", 1)] + (extra_lines or [])
        return _model("ds", blocks, lines)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_local_store_write_before_read_same_step(self):
        lua = _compile(self._store_model())
        rows, _, _ = _run(lua, [0.0, 0.01, 0.02])
        self.assertEqual([r[0] for r in rows], [2.0, 2.0, 2.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_local_store_initial_value_vector(self):
        blocks = [
            _blk("DataStoreMemory", "MEM", DataStoreName='"A"', InitialValue='"[1 2 3]"'),
            _blk("DataStoreRead", "R", DataStoreName='"A"'),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("R", 1, "Y", 1)]
        lua = _compile(_model("dsv", blocks, lines))
        rows, _, _ = _run(lua, [0.0])
        self.assertEqual(rows[0], [1.0, 2.0, 3.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_local_store_read_modify_write_uses_old_value(self):
        # Read B -> Sum(+1) -> Write B ; Read B -> Y : 0,1,2,3,4
        blocks = [
            _blk("DataStoreMemory", "MEM", DataStoreName='"B"', InitialValue='"0"'),
            _blk("DataStoreRead", "R", DataStoreName='"B"'),
            _blk("Constant", "ONE", Value='"1"'),
            _blk("Sum", "S", Inputs='"++"', Ports="[2, 1]"),
            _blk("DataStoreWrite", "W", DataStoreName='"B"'),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("R", 1, "Y", 1), _ln("R", 1, "S", 1), _ln("ONE", 1, "S", 2),
                 _ln("S", 1, "W", 1)]
        lua = _compile(_model("rmw", blocks, lines))
        rows, _, _ = _run(lua, TIMES)
        self.assertEqual([r[0] for r in rows], [0.0, 1.0, 2.0, 3.0, 4.0])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_local_store_scope_visible_in_subsystem(self):
        # Data Store Memory at root, Read/Write inside a virtual subsystem
        inner_blocks = [
            _blk("DataStoreRead", "R", DataStoreName='"A"'),
            _blk("Gain", "G", Gain='"3"', Ports="[1, 1]"),
            _blk("Outport", "Out1", Port='"1"', Ports="[1, 1]"),
        ]
        inner_lines = [_ln("R", 1, "G", 1), _ln("G", 1, "Out1", 1)]
        sub = "\n".join([
            "Block {", "  BlockType SubSystem", '  Name "Sub"', "  Ports [0, 1]", "  System {",
            '    Name "Sub"',
            "\n".join("    " + ln for ln in "\n".join(inner_blocks + inner_lines).splitlines()),
            "  }", "}",
        ])
        blocks = [
            _blk("DataStoreMemory", "MEM", DataStoreName='"A"', InitialValue='"2"'),
            sub,
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("Sub", 1, "Y", 1)]
        lua = _compile(_model("dss", blocks, lines))
        rows, _, _ = _run(lua, [0.0])
        self.assertEqual(rows[0], [6.0])

    def test_data_store_memory_not_counted_as_block(self):
        lua = _compile(self._store_model())
        self.assertIn("blocks       : 3 ", lua)  # U, W, R (Memory is storage only)

    def test_indexed_data_store_access_rejected(self):
        blocks = [
            _blk("DataStoreMemory", "MEM", DataStoreName='"A"'),
            _blk("DataStoreRead", "R", DataStoreName='"A"', EnableIndexing='"on"'),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("R", 1, "Y", 1)]
        with self.assertRaises(UnsupportedBlockError) as cm:
            _compile(_model("dsi", blocks, lines))
        self.assertIn("EnableIndexing", str(cm.exception))


class TestDataStoreLoops(unittest.TestCase):
    """Feedback loops across data stores (verified against Simulink R2024b)."""

    @staticmethod
    def _cross_model():
        # A <- Read B + 1 ; B <- Read A + 1 ; Y1 <- Read A, Y2 <- Read B
        blocks = [
            _blk("DataStoreMemory", "MA", DataStoreName='"A"', InitialValue='"0"'),
            _blk("DataStoreMemory", "MB", DataStoreName='"B"', InitialValue='"0"'),
            _blk("DataStoreRead", "RA", DataStoreName='"A"'),
            _blk("DataStoreRead", "RB", DataStoreName='"B"'),
            _blk("DataStoreWrite", "WA", DataStoreName='"A"'),
            _blk("DataStoreWrite", "WB", DataStoreName='"B"'),
            _blk("Constant", "U", Value='"1"'),
            _blk("Sum", "SA", Inputs='"++"', Ports="[2, 1]"),
            _blk("Sum", "SB", Inputs='"++"', Ports="[2, 1]"),
            _blk("Outport", "Y1", Port='"1"'),
            _blk("Outport", "Y2", Port='"2"'),
        ]
        lines = [
            _ln("RB", 1, "SA", 1), _ln("U", 1, "SA", 2), _ln("SA", 1, "WA", 1),
            _ln("RA", 1, "SB", 1), _ln("U", 1, "SB", 2), _ln("SB", 1, "WB", 1),
            _ln("RA", 1, "Y1", 1), _ln("RB", 1, "Y2", 1),
        ]
        return _model("dsloop2", blocks, lines)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_two_store_loop_matches_simulink(self):
        # Simulink probe (probe_dsloop2 X1): RA/RB = [1,0],[3,2],[5,4],...
        lua = _compile(self._cross_model())
        rows, _, _ = _run(lua, [0.0, 0.1, 0.2, 0.3, 0.4])
        self.assertEqual(rows, [[1.0, 0.0], [3.0, 2.0], [5.0, 4.0],
                                [7.0, 6.0], [9.0, 8.0]])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_three_store_loop_keeps_first_store_write_first(self):
        # A <- B+1, B <- C+1, C <- A+1 ; D <- 5 (write-first sibling)
        # Simulink probe (X2): [1,0,0,5], [2,1,2,5], [4,3,3,5], [5,4,5,5]
        blocks = []
        for nm in "ABCD":
            blocks.append(_blk("DataStoreMemory", "M" + nm,
                               DataStoreName='"%s"' % nm, InitialValue='"0"'))
        for nm in "ABCD":
            blocks.append(_blk("DataStoreRead", "R" + nm, DataStoreName='"%s"' % nm))
            blocks.append(_blk("DataStoreWrite", "W" + nm, DataStoreName='"%s"' % nm))
        blocks += [_blk("Constant", "U", Value='"1"'),
                   _blk("Constant", "V", Value='"5"')]
        for nm in "ABC":
            blocks.append(_blk("Sum", "S" + nm, Inputs='"++"', Ports="[2, 1]"))
        for k in range(1, 5):
            blocks.append(_blk("Outport", "Y%d" % k, Port='"%d"' % k))
        lines = [
            _ln("RB", 1, "SA", 1), _ln("U", 1, "SA", 2), _ln("SA", 1, "WA", 1),
            _ln("RC", 1, "SB", 1), _ln("U", 1, "SB", 2), _ln("SB", 1, "WB", 1),
            _ln("RA", 1, "SC", 1), _ln("U", 1, "SC", 2), _ln("SC", 1, "WC", 1),
            _ln("V", 1, "WD", 1),
            _ln("RA", 1, "Y1", 1), _ln("RB", 1, "Y2", 1),
            _ln("RC", 1, "Y3", 1), _ln("RD", 1, "Y4", 1),
        ]
        lua = _compile(_model("dsloop3", blocks, lines))
        rows, _, _ = _run(lua, [0.0, 0.1, 0.2, 0.3])
        self.assertEqual(rows, [[1.0, 0.0, 0.0, 5.0], [2.0, 1.0, 2.0, 5.0],
                                [4.0, 3.0, 3.0, 5.0], [5.0, 4.0, 5.0, 5.0]])

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_two_external_globals_in_cycle(self):
        # G <- Read H + 1 ; H <- Read G + 1 (both external globals)
        blocks = [
            _blk("DataStoreRead", "RG", DataStoreName='"G"'),
            _blk("DataStoreRead", "RH", DataStoreName='"H"'),
            _blk("DataStoreWrite", "WG", DataStoreName='"G"'),
            _blk("DataStoreWrite", "WH", DataStoreName='"H"'),
            _blk("Constant", "U", Value='"1"'),
            _blk("Sum", "SG", Inputs='"++"', Ports="[2, 1]"),
            _blk("Sum", "SH", Inputs='"++"', Ports="[2, 1]"),
            _blk("Outport", "Y1", Port='"1"'),
            _blk("Outport", "Y2", Port='"2"'),
        ]
        lines = [
            _ln("RH", 1, "SG", 1), _ln("U", 1, "SG", 2), _ln("SG", 1, "WG", 1),
            _ln("RG", 1, "SH", 1), _ln("U", 1, "SH", 2), _ln("SH", 1, "WH", 1),
            _ln("RG", 1, "Y1", 1), _ln("RH", 1, "Y2", 1),
        ]
        lua_src = _compile(_model("gloop", blocks, lines))
        _, fn = load(lua_src)
        # External globals are positional parameters (sorted: G then H).
        # Carry both values across calls: the "write-before-read" store (G)
        # produces its new value in the same call it is read.
        got = []
        G = H = 0.0
        for k in range(4):
            y = fn(0.1 * k, G, H)
            p = y if isinstance(y, tuple) else (y,)
            got.append([float(p[0][1]), float(p[1][1])])
            G, H = H + 1.0, got[-1][0] + 1.0
        self.assertEqual(got, [[1.0, 0.0], [3.0, 2.0], [5.0, 4.0], [7.0, 6.0]])


class TestExternalGlobals(unittest.TestCase):
    def _global_model(self):
        # Data Store Read/Write without a Data Store Memory in the model:
        # G is read, H is written; both are external global variables.
        blocks = [
            _blk("DataStoreRead", "RG", DataStoreName='"G"'),
            _blk("Gain", "K", Gain='"2"', Ports="[1, 1]"),
            _blk("Outport", "Y", Port='"1"'),
            _blk("Constant", "C", Value='"3"'),
            _blk("DataStoreWrite", "WH", DataStoreName='"H"'),
        ]
        lines = [_ln("RG", 1, "K", 1), _ln("K", 1, "Y", 1), _ln("C", 1, "WH", 1)]
        return _model("gmodel", blocks, lines)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_globals_are_function_parameters(self):
        lua_src = _compile(self._global_model())
        self.assertIn("function model(t, G, H)", lua_src)
        self.assertIn('["G"] = G', lua_src)
        self.assertNotIn("function Model:step", lua_src)

        _, fn = load(lua_src)
        y = fn(0.0, 5.0, 0.0)
        self.assertAlmostEqual(float(y[1]), 10.0)
        y2 = fn(0.01, 5.0, 0.0)
        self.assertAlmostEqual(float(y2[1]), 10.0)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_globals_default_zero_and_custom_value(self):
        lua_src = _compile(self._global_model())
        _, fn = load(lua_src)
        y = fn(0.0)                # G omitted -> nil -> treated as zero
        self.assertAlmostEqual(float(y[1]), 0.0)
        y2 = fn(0.0, 7.0)
        self.assertAlmostEqual(float(y2[1]), 14.0)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_external_global_write_then_read_same_step(self):
        blocks = [
            _blk("Constant", "C", Value='"4"'),
            _blk("DataStoreWrite", "W", DataStoreName='"G"'),
            _blk("DataStoreRead", "R", DataStoreName='"G"'),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("C", 1, "W", 1), _ln("R", 1, "Y", 1)]
        lua_src = _compile(_model("gw", blocks, lines))
        _, fn = load(lua_src)
        y = fn(0.0, 0.0)
        self.assertAlmostEqual(float(y[1]), 4.0)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_unconnected_demux_broadcasts_scalar(self):
        # An unconnected Demux input compiles to rt.ZERO (1 element); a 4-port
        # demux must broadcast it instead of crashing on the even-split check.
        # Exercise the inlined runtime directly (it is emitted into every file).
        lua_src = self._tank_source() if hasattr(self, "_tank_source") else _compile(
            _model("m", [], []))
        lua, _ = load(lua_src + chr(10) + "_G.__rt = rt")
        rt = lua.globals()["__rt"]
        d = rt.demux(rt.ZERO, 4)                   # was: 1 elem cannot split into 4
        self.assertEqual([float(t[1]) for t in d], [0.0] * 4)
        s = rt.split(rt.sig(5.0), lua.table(1, 1))  # scalar broadcast via split
        self.assertEqual([float(t[1]) for t in s], [5.0, 5.0])


class TestPureFunction(unittest.TestCase):
    """The generated chunk defines one global function; state lives outside."""

    def _tank_source(self):
        tank = os.path.join(ROOT, "examples", "tank.mdl")
        return compile_model(tank, func_name="Tank")

    def test_source_shape(self):
        lua_src = self._tank_source()
        self.assertIn("function Tank(t, ", lua_src)
        self.assertIn("local s = {}", lua_src)
        self.assertIn("dt = t - _last_t", lua_src)
        self.assertNotIn("return M", lua_src)
        self.assertNotIn("function Model:step", lua_src)
        self.assertNotIn("setmetatable(M, {", lua_src)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_dt_inferred_from_t(self):
        blocks = [
            _blk("Constant", "C", Value='"1"'),
            _blk("Integrator", "I"),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("C", 1, "I", 1), _ln("I", 1, "Y", 1)]
        lua_src = _compile(_model("dtinf", blocks, lines), func_name="DtFn")
        _, fn = load(lua_src)
        o1 = fn(0.0)
        o2 = fn(0.5)
        o3 = fn(1.0)
        self.assertAlmostEqual(float(o1[1]), 0.0)
        self.assertAlmostEqual(float(o2[1]), 0.0)
        self.assertAlmostEqual(float(o3[1]), 0.5)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_fresh_chunk_resets_state(self):
        lua_src = self._tank_source()
        _, f = load(lua_src)
        for k in range(31):
            t = round(k * 0.01, 10)
            f(t, 1.0, 0.0)
        a = f(0.31, 1.0, 0.0)
        _, fresh1 = load(lua_src)
        c = fresh1(0.0, 1.0, 0.0)
        _, fresh2 = load(lua_src)
        c2 = fresh2(0.0, 1.0, 0.0)
        self.assertAlmostEqual(float(c[1][1]), float(c2[1][1]), places=9)
        self.assertNotAlmostEqual(float(a[1][1]), float(c[1][1]), places=2)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_tank_trajectory(self):
        lua_src = self._tank_source()
        _, fn = load(lua_src)
        rows = []
        for k in range(31):
            t = round(k * 0.01, 10)
            sp = 1.0 if t >= 0.2 else 0.0
            ds = 0.3 if t >= 1.2 else 0.0
            y = fn(t, sp, ds)
            rows.append((float(y[0][1]), float(y[1][1])))
        self.assertEqual(len(rows), 31)
        self.assertGreater(rows[-1][0], rows[0][0])

class TestFlatFunction(unittest.TestCase):
    """The only style: function NAME(t, p1..pN, g1..gM), state in file locals."""

    def test_function_shape_and_call(self):
        mdl = _model("flat", [
            _blk("Inport", "throttle", Port="1"),
            _blk("Gain", "G", Gain="2"),
            _blk("Outport", "cmd", Port="1"),
        ], [_ln("throttle", 1, "G", 1), _ln("G", 1, "cmd", 1)])
        src = _compile(mdl, func_name="MyModel")
        self.assertIn("function MyModel(t, throttle)", src)
        self.assertIn("return v[", src)
        self.assertIn("local s = {}", src)
        self.assertIn("dt = t - _last_t", src)
        self.assertNotIn("function Model:step", src)
        self.assertNotIn("return M", src)
        self.assertNotIn("M.fn", src)
        if HAVE_LUA:
            _, f = load(src)
            y = f(0.0, 3)
            self.assertAlmostEqual(float(y[1]), 6.0)

    def test_function_state_advances(self):
        mdl = _model("flatstate", [
            _blk("Inport", "u", Port="1"),
            _blk("UnitDelay", "D", InitialCondition='"0"'),
            _blk("Outport", "y", Port="1"),
        ], [_ln("u", 1, "D", 1), _ln("D", 1, "y", 1)])
        src = _compile(mdl, func_name="DelayFn")
        if HAVE_LUA:
            _, f = load(src)
            self.assertAlmostEqual(float(f(0.0, 1)[1]), 0.0)
            self.assertAlmostEqual(float(f(0.01, 2)[1]), 1.0)
            self.assertAlmostEqual(float(f(0.02, 3)[1]), 2.0)
            _, fresh = load(src)          # fresh chunk resets state
            self.assertAlmostEqual(float(fresh(0.0, 9)[1]), 0.0)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_globals_are_parameters(self):
        blocks = [
            _blk("DataStoreRead", "RG", DataStoreName='"G"'),
            _blk("Gain", "K", Gain='"2"', Ports="[1, 1]"),
            _blk("Outport", "Y", Port='"1"'),
            _blk("Constant", "C", Value='"3"'),
            _blk("DataStoreWrite", "WH", DataStoreName='"H"'),
        ]
        lines = [_ln("RG", 1, "K", 1), _ln("K", 1, "Y", 1), _ln("C", 1, "WH", 1)]
        src = _compile(_model("gmodel", blocks, lines), func_name="GlobalFn")
        self.assertIn("function GlobalFn(t, G, H)", src)
        self.assertNotIn("M.set_global", src)
        self.assertNotIn("M.fn", src)
        _, f = load(src)
        self.assertAlmostEqual(float(f(0.0, 5.0, 0.0)[1]), 10.0)
        self.assertAlmostEqual(float(f(0.01, 7.0, 0.0)[1]), 14.0)

    @unittest.skipUnless(HAVE_LUA, "lupa not installed")
    def test_dt_comes_from_time_parameter(self):
        blocks = [
            _blk("Constant", "C", Value='"1"'),
            _blk("Integrator", "I"),
            _blk("Outport", "Y", Port='"1"'),
        ]
        lines = [_ln("C", 1, "I", 1), _ln("I", 1, "Y", 1)]
        src = _compile(_model("flatdt", blocks, lines), func_name="DtFn")
        self.assertIn("function DtFn(t)", src)
        _, f = load(src)
        self.assertAlmostEqual(float(f(0.0)[1]), 0.0)
        self.assertAlmostEqual(float(f(0.5)[1]), 0.0)
        self.assertAlmostEqual(float(f(1.0)[1]), 0.5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
