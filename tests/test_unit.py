"""Unit tests for simulink2lua (no Simulink / MATLAB required)."""
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from simulink2lua import (  # noqa: E402
    AlgebraicLoopError, ParamError, UnsupportedBlockError, compile_model,
)
from simulink2lua.matlab_expr import (  # noqa: E402
    ExprError, Mat, coerce, parse, to_matrix, to_scalar, to_vector,
)
from simulink2lua.mdl_parser import parse_mdl  # noqa: E402
from simulink2lua.model import find_scope_system, load_model  # noqa: E402
from simulink2lua.netlist import flatten  # noqa: E402

try:
    from lupa import LuaRuntime
    HAVE_LUA = True
except Exception:  # pragma: no cover
    HAVE_LUA = False


def mdl_text(name, blocks, lines):
    """Build a legacy .mdl file in the classic newline-separated format.

    blocks: list of (block_name, block_type, {param: mdl_text_value})
    lines : list of {mdl_key: mdl_text_value}  (e.g. SrcBlock '"u"', SrcPort 1)
    """
    out = ['Model {', '  Name "%s"' % name, '  System {', '    Name "%s"' % name]
    for bname, btype, params in blocks:
        out.append('    Block {')
        out.append('      BlockType %s' % btype)
        out.append('      Name "%s"' % bname)
        for k, v in params.items():
            out.append('      %s %s' % (k, v))
        out.append('    }')
    for line in lines:
        out.append('    Line {')
        for k, v in line.items():
            out.append('      %s %s' % (k, v))
        out.append('    }')
    out.append('  }')
    out.append('}')
    return "\n".join(out) + "\n"


def edge(src, sport, dst, dport):
    return {"SrcBlock": '"%s"' % src, "SrcPort": sport,
            "DstBlock": '"%s"' % dst, "DstPort": dport}


def _load_text(text, suffix=".mdl"):
    fd, path = tempfile.mkstemp(suffix=suffix)
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
        fh.write(text)
    return path


def _run_lua(lua_source, steps):
    """Execute generated Lua and run ``steps`` = [(t, {input_index: value}), ...].

    Returns a list of outputs; every output port is a list of floats.
    """
    lua = LuaRuntime(unpack_returned_tuples=True)
    module = lua.execute(lua_source)
    mdl = module.new(lua.table(dt=0.01))
    results = []
    for t, inputs in steps:
        args = [inputs[k] for k in sorted(inputs)]
        y = mdl.step(mdl, lua.table(*args), t)
        ports = []
        for i in range(1, len(y) + 1):
            arr = y[i]
            ports.append([float(arr[j]) for j in range(1, len(arr) + 1)])
        results.append(ports)
    return results


# ----------------------------------------------------------------------------
# hand written legacy .mdl model with a nested subsystem and a Goto/From pair
# ----------------------------------------------------------------------------
LEGACY_MINI = r'''
# hand written legacy .mdl model
Model {
  Name			"mini"
  System {
    Name			"mini"
    Block {
      BlockType			Inport
      Name			"u"
      Port			"1"
      Ports			[1, 1]
    }
    Block {
      BlockType			SubSystem
      Name			"Ctrl"
      Ports			[1, 1]
      System {
        Name			"Ctrl"
        Block {
          BlockType			Inport
          Name			"x"
          Port			"1"
          Ports			[1, 1]
        }
        Block {
          BlockType			Sum
          Name			"s"
          Ports			[2, 1]
          Inputs			"+-"
        }
        Block {
          BlockType			Gain
          Name			"k"
          Ports			[1, 1]
          Gain			"2"
        }
        Block {
          BlockType			Outport
          Name			"y"
          Port			"1"
          Ports			[1, 1]
        }
        Block {
          BlockType			From
          Name			"F"
          Ports			[0, 1]
          GotoTag			"fb"
        }
        Line {
          SrcBlock			"x"
          SrcPort			1
          DstBlock			"s"
          DstPort			1
        }
        Line {
          SrcBlock			"F"
          SrcPort			1
          DstBlock			"s"
          DstPort			2
        }
        Line {
          SrcBlock			"s"
          SrcPort			1
          DstBlock			"k"
          DstPort			1
        }
        Line {
          SrcBlock			"k"
          SrcPort			1
          DstBlock			"y"
          DstPort			1
        }
      }
    }
    Block {
      BlockType			UnitDelay
      Name			"d"
      Ports			[1, 1]
      InitialCondition		"0.25"
    }
    Block {
      BlockType			Goto
      Name			"G"
      Ports			[1, 0]
      GotoTag			"fb"
      TagVisibility		"global"
    }
    Block {
      BlockType			Outport
      Name			"o"
      Port			"1"
      Ports			[1, 1]
    }
    Block {
      BlockType			Outport
      Name			"o2"
      Port			"2"
      Ports			[1, 1]
    }
    Block {
      BlockType			Scope
      Name			"sc"
      Ports			[1, 0]
    }
    Line {
      SrcBlock			"u"
      SrcPort			1
      DstBlock			"Ctrl"
      DstPort			1
    }
    Line {
      SrcBlock			"u"
      SrcPort			1
      DstBlock			"d"
      DstPort			1
      Branch {
        DstBlock			"sc"
        DstPort			1
      }
    }
    Line {
      SrcBlock			"Ctrl"
      SrcPort			1
      DstBlock			"o"
      DstPort			1
    }
    Line {
      SrcBlock			"d"
      SrcPort			1
      DstBlock			"G"
      DstPort			1
    }
    Line {
      SrcBlock			"d"
      SrcPort			1
      DstBlock			"o2"
      DstPort			1
    }
  }
}
'''

LOOP_MODEL = mdl_text(
    "loop",
    [("u", "Inport", {"Port": '"1"', "Ports": "[1, 1]"}),
     ("s", "Sum", {"Ports": "[2, 1]", "Inputs": '"++"'}),
     ("g", "Gain", {"Ports": "[1, 1]", "Gain": '"0.5"'}),
     ("o", "Outport", {"Port": '"1"', "Ports": "[1, 1]"})],
    [edge("u", 1, "s", 1), edge("s", 1, "g", 1),
     edge("g", 1, "s", 2), edge("g", 1, "o", 1)],
)

PARAM_MODEL = mdl_text(
    "param",
    [("c", "Constant", {"Ports": "[0, 1]", "Value": '"[1; 2]"'}),
     ("g", "Gain", {"Ports": "[1, 1]", "Gain": '"[1 2; 3 4]*Kp"',
                    "Multiplication": '"Matrix(K*u)"'}),
     ("o", "Outport", {"Port": '"1"', "Ports": "[1, 1]"})],
    [edge("c", 1, "g", 1), edge("g", 1, "o", 1)],
)

UNSUPPORTED_MODEL = mdl_text(
    "unsup",
    [("u", "Inport", {"Port": '"1"', "Ports": "[1, 1]"}),
     ("f", "Fcn", {"Ports": "[1, 1]", "Expr": '"u(1)^2"'}),
     ("o", "Outport", {"Port": '"1"', "Ports": "[1, 1]"})],
    [edge("u", 1, "f", 1), edge("f", 1, "o", 1)],
)

# ----------------------------------------------------------------------------
# matlab_expr
# ----------------------------------------------------------------------------
class TestMatlabExpr(unittest.TestCase):
    def test_scalars(self):
        self.assertAlmostEqual(parse("2.5"), 2.5)
        self.assertAlmostEqual(parse("-1e-3"), -1e-3)
        self.assertAlmostEqual(parse("2*pi"), 2 * math.pi)
        self.assertAlmostEqual(parse("1/4"), 0.25)
        self.assertAlmostEqual(parse("2^3^2"), 64.0)   # left associative like MATLAB
        self.assertAlmostEqual(parse("-2^2"), -4.0)
        self.assertAlmostEqual(parse("2^-1"), 0.5)
        self.assertAlmostEqual(parse("sqrt(9)+abs(-2)"), 5.0)
        self.assertAlmostEqual(parse("10^u".replace("u", "2")), 100.0)

    def test_vectors_and_matrices(self):
        self.assertEqual(to_vector(parse("[1 2 3]")), [1.0, 2.0, 3.0])
        m = to_matrix(parse("[1 2; 3 4]"))
        self.assertEqual(m.shape, (2, 2))
        self.assertEqual(m.rows, [[1.0, 2.0], [3.0, 4.0]])
        self.assertEqual(to_vector(parse("[1 -2]")), [1.0, -2.0])   # whitespace -> new element
        self.assertEqual(to_vector(parse("[1 - 2]")), [-1.0])       # spaces around '-' -> subtraction
        self.assertEqual(to_vector(parse("[1-2]")), [-1.0])
        self.assertEqual(to_vector(parse("[2*pi, 0]")), [2 * math.pi, 0.0])
        five = parse("[5]")
        self.assertIsInstance(five, Mat)
        self.assertEqual(to_scalar(five), 5.0)
        self.assertEqual(to_matrix(parse("[1 2; 3 4]'")).rows, [[1.0, 3.0], [2.0, 4.0]])
        self.assertEqual(to_scalar(parse("[1 2]*[3; 4]")), 11.0)

    def test_env_and_errors(self):
        self.assertAlmostEqual(to_scalar(coerce("Kp*2", {"Kp": 2.5})), 5.0)
        with self.assertRaises(ExprError):
            parse("Kp*2")
        with self.assertRaises(ExprError):
            parse("[1, 2")
        with self.assertRaises(ExprError):
            parse("sin(1, 2)")
        with self.assertRaises(ExprError):
            parse("1 +")
        self.assertTrue(math.isinf(parse("1/0")))


# ----------------------------------------------------------------------------
# mdl parser + netlist
# ----------------------------------------------------------------------------
class TestModelParsing(unittest.TestCase):
    def test_legacy_mdl_parse(self):
        node = parse_mdl(LEGACY_MINI)
        self.assertEqual(node.kind, "Model")
        self.assertEqual(node.get("Name"), "mini")
        system = node.get("System")
        self.assertEqual(len(system.getall("Block")), 7)
        ctrl = [b for b in system.getall("Block") if b.get("Name") == "Ctrl"][0]
        self.assertIsNotNone(ctrl.get("System"))
        self.assertEqual(len(ctrl.get("System").getall("Block")), 5)

    def test_quoted_strings_and_comments(self):
        text = '\n'.join([
            '# comment line',
            'Model {',
            '  Name "a ""quoted"" name"',
            '  System {',
            '    Name "x"',
            '    Block {',
            '      BlockType Constant',
            '      Name "c"',
            '      Value [1, 2]',
            '      Note "hello # world"',
            '    }',
            '  }',
            '}',
        ])
        node = parse_mdl(text)
        self.assertEqual(node.get("Name"), 'a "quoted" name')
        blk = node.get("System").getall("Block")[0]
        self.assertEqual(blk.get("Value"), [1.0, 2.0])
        self.assertEqual(blk.get("Note"), "hello # world")

    def test_flatten_mini(self):
        path = _load_text(LEGACY_MINI)
        try:
            root = load_model(path)
            flat = flatten(root, source=path)
            self.assertEqual(flat.n_inputs, 1)
            self.assertEqual(len(flat.outputs), 2)
            paths = sorted(fb.path for fb in flat.blocks)
            self.assertEqual(paths, ["Ctrl/k", "Ctrl/s", "d"])
            s = [fb for fb in flat.blocks if fb.path == "Ctrl/s"][0]
            self.assertEqual(s.inputs[0], ("in", 0))
            d = [fb for fb in flat.blocks if fb.path == "d"][0]
            self.assertEqual(s.inputs[1], ("blk", d.id, 0))
            k = [fb for fb in flat.blocks if fb.path == "Ctrl/k"][0]
            self.assertEqual(flat.outputs[0], ("blk", k.id, 0))
            self.assertEqual(flat.outputs[1], ("blk", d.id, 0))
        finally:
            os.remove(path)

    def test_find_scope_subsystem(self):
        path = _load_text(LEGACY_MINI)
        try:
            root = load_model(path)
            sysm, spath = find_scope_system(root, "Ctrl")
            self.assertEqual(spath, "Ctrl")
            self.assertIn("k", sysm.blocks)
            with self.assertRaises(Exception):
                find_scope_system(root, "DoesNotExist")
        finally:
            os.remove(path)


# ----------------------------------------------------------------------------
# code generation + Lua execution
# ----------------------------------------------------------------------------
class TestCodegen(unittest.TestCase):
    def test_compile_mini(self):
        path = _load_text(LEGACY_MINI)
        try:
            lua = compile_model(path)
            self.assertIn("function Model:step(u, t)", lua)
            self.assertIn("return M", lua)
            if HAVE_LUA:
                res = _run_lua(lua, [(0.0, {1: 3.0}), (0.01, {1: 5.0}), (0.02, {1: 5.0})])
                # y = 2*(u - u_prev), UnitDelay initial state 0.25
                self.assertAlmostEqual(res[0][0][0], 2 * (3.0 - 0.25))
                self.assertAlmostEqual(res[0][1][0], 0.25)
                self.assertAlmostEqual(res[1][0][0], 2 * (5.0 - 3.0))
                self.assertAlmostEqual(res[1][1][0], 3.0)
                self.assertAlmostEqual(res[2][0][0], 2 * (5.0 - 5.0))
                self.assertAlmostEqual(res[2][1][0], 5.0)
        finally:
            os.remove(path)

    def test_compile_subsystem_scope(self):
        text = mdl_text(
            "wrap",
            [("u", "Inport", {"Port": '"1"', "Ports": "[1, 1]"}),
             ("Wrap", "SubSystem", {"Ports": "[1, 1]"}),
             ("o", "Outport", {"Port": '"1"', "Ports": "[1, 1]"})],
            [edge("u", 1, "Wrap", 1), edge("Wrap", 1, "o", 1)],
        )
        # splice a nested subsystem body in multi-line form
        inner = """
      System {
        Name "Wrap"
        Block {
          BlockType Inport
          Name "a"
          Port "1"
          Ports [1, 1]
        }
        Block {
          BlockType Gain
          Name "g"
          Ports [1, 1]
          Gain "3"
        }
        Block {
          BlockType Outport
          Name "b"
          Port "1"
          Ports [1, 1]
        }
        Line {
          SrcBlock "a"
          SrcPort 1
          DstBlock "g"
          DstPort 1
        }
        Line {
          SrcBlock "g"
          SrcPort 1
          DstBlock "b"
          DstPort 1
        }
      }"""
        text = text.replace('      Name "Wrap"\n      Ports [1, 1]\n    }',
                            '      Name "Wrap"\n      Ports [1, 1]\n' + inner + '\n    }', 1)
        path = _load_text(text)
        try:
            lua = compile_model(path, subsystem="Wrap")
            self.assertIn("M.n_inputs = 1", lua)
            self.assertIn("M.n_outputs = 1", lua)
            if HAVE_LUA:
                res = _run_lua(lua, [(0.0, {1: 4.0})])
                self.assertAlmostEqual(res[0][0][0], 12.0)
        finally:
            os.remove(path)

    def test_algebraic_loop(self):
        path = _load_text(LOOP_MODEL)
        try:
            with self.assertRaises(AlgebraicLoopError) as cm:
                compile_model(path)
            msg = str(cm.exception)
            self.assertIn("algebraic loop", msg)
            self.assertIn("g -> s", msg)
        finally:
            os.remove(path)

    def test_unsupported_block(self):
        path = _load_text(UNSUPPORTED_MODEL)
        try:
            with self.assertRaises(UnsupportedBlockError) as cm:
                compile_model(path)
            self.assertIn("f", str(cm.exception))
            self.assertIn("Fcn", str(cm.exception))
        finally:
            os.remove(path)

    def test_unsupported_listed_before_runtime(self):
        text = UNSUPPORTED_MODEL.replace(
            '      Expr "u(1)^2"\n    }',
            '      Expr "u(1)^2"\n    }\n'
            '    Block {\n'
            '      BlockType S-Function\n'
            '      Name "sf"\n'
            '      Ports [1, 1]\n'
            '    }')
        path = _load_text(text)
        try:
            with self.assertRaises(UnsupportedBlockError) as cm:
                compile_model(path)
            self.assertEqual(len(cm.exception.entries), 2)
        finally:
            os.remove(path)

    def test_param_expression_and_define(self):
        path = _load_text(PARAM_MODEL)
        try:
            with self.assertRaises(ParamError) as cm:
                compile_model(path)
            self.assertIn("Kp", str(cm.exception))
            lua = compile_model(path, env={"Kp": 2.0})
            self.assertIn("rt.matvec", lua)
            if HAVE_LUA:
                res = _run_lua(lua, [(0.0, {})])
                got = res[0][0]
                # gain = 2 * [1 2; 3 4] applied to [1; 2] -> [10, 22]
                self.assertEqual(len(got), 2)
                self.assertAlmostEqual(got[0], 10.0)
                self.assertAlmostEqual(got[1], 22.0)
        finally:
            os.remove(path)

    def test_goto_visibility_local_vs_global(self):
        from simulink2lua.netlist import flatten

        def model_text(visibility):
            inner = "\n".join([
                '      System {',
                '        Name "Sub"',
                '        Block {',
                '          BlockType From',
                '          Name "F"',
                '          Ports [0, 1]',
                '          GotoTag "tag1"',
                '        }',
                '        Block {',
                '          BlockType Outport',
                '          Name "y"',
                '          Port "1"',
                '          Ports [1, 1]',
                '        }',
                '        Line {',
                '          SrcBlock "F"',
                '          SrcPort 1',
                '          DstBlock "y"',
                '          DstPort 1',
                '        }',
                '      }',
            ])
            return "\n".join([
                'Model {',
                '  Name "frag"',
                '  System {',
                '    Name "frag"',
                '    Block {',
                '      BlockType Inport',
                '      Name "u"',
                '      Port "1"',
                '      Ports [1, 1]',
                '    }',
                '    Block {',
                '      BlockType Goto',
                '      Name "G"',
                '      Ports [1, 0]',
                '      GotoTag "tag1"',
                '      TagVisibility "%s"' % visibility,
                '    }',
                '    Block {',
                '      BlockType SubSystem',
                '      Name "Sub"',
                '      Ports [0, 1]',
                inner,
                '    }',
                '    Block {',
                '      BlockType Outport',
                '      Name "o"',
                '      Port "1"',
                '      Ports [1, 1]',
                '    }',
                '    Line {',
                '      SrcBlock "u"',
                '      SrcPort 1',
                '      DstBlock "G"',
                '      DstPort 1',
                '    }',
                '    Line {',
                '      SrcBlock "Sub"',
                '      SrcPort 1',
                '      DstBlock "o"',
                '      DstPort 1',
                '    }',
                '  }',
                '}',
            ])

        # default/local visibility: From inside Sub cannot see the root Goto -> 0 + warning
        path = _load_text(model_text("local"))
        try:
            root = load_model(path)
            flat = flatten(root, source=path)
            self.assertEqual(len(flat.warnings), 1)
            self.assertIn("tag1", flat.warnings[0])
            lua = compile_model(path)
            if HAVE_LUA:
                res = _run_lua(lua, [(0.0, {1: 2.5})])
                self.assertEqual(res[0][0], [0.0])
        finally:
            os.remove(path)

        # global visibility: the From resolves to u
        path = _load_text(model_text("global"))
        try:
            root = load_model(path)
            flat = flatten(root, source=path)
            self.assertEqual(flat.warnings, [])
            lua = compile_model(path)
            if HAVE_LUA:
                res = _run_lua(lua, [(0.0, {1: 2.5})])
                self.assertEqual(res[0][0], [2.5])
        finally:
            os.remove(path)

    def test_cli_roundtrip(self):
        import subprocess
        root_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        path = _load_text(LEGACY_MINI)
        out = path[:-4] + ".lua"
        try:
            r = subprocess.run([sys.executable, "-m", "simulink2lua", path, "-o", out],
                               cwd=root_dir, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertTrue(os.path.exists(out))
            with open(out, encoding="utf-8") as fh:
                self.assertIn("function Model:step", fh.read())
            r2 = subprocess.run([sys.executable, "-m", "simulink2lua", path, "--print-netlist"],
                                cwd=root_dir, capture_output=True, text=True)
            self.assertEqual(r2.returncode, 0, r2.stderr)
            self.assertIn("Ctrl/k", r2.stdout)
            r3 = subprocess.run([sys.executable, "-m", "simulink2lua", path, "--check"],
                                cwd=root_dir, capture_output=True, text=True)
            self.assertEqual(r3.returncode, 0, r3.stderr)
            self.assertIn("ok:", r3.stdout)
        finally:
            for p in (path, out):
                if os.path.exists(p):
                    os.remove(p)

    def test_cli_error_exit_code(self):
        import subprocess
        root_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        path = _load_text(LOOP_MODEL)
        try:
            r = subprocess.run([sys.executable, "-m", "simulink2lua", path, "-o", path + ".lua"],
                               cwd=root_dir, capture_output=True, text=True)
            self.assertEqual(r.returncode, 1)
            self.assertIn("algebraic loop", r.stderr)
        finally:
            os.remove(path)


class TestRuntimeBlocks(unittest.TestCase):
    def _compile(self, blocks, lines):
        text = mdl_text("t", blocks, lines)
        path = _load_text(text)
        try:
            return compile_model(path)
        finally:
            os.remove(path)

    def test_saturation_then_deadzone(self):
        lua = self._compile(
            [("u", "Inport", {"Port": '"1"', "Ports": "[1, 1]"}),
             ("sat", "Saturation", {"Ports": "[1, 1]", "UpperLimit": '"0.75"', "LowerLimit": '"-0.5"'}),
             ("dz", "DeadZone", {"Ports": "[1, 1]", "LowerValue": '"0.5"', "UpperValue": '"0.7"'}),
             ("o", "Outport", {"Port": '"1"', "Ports": "[1, 1]"})],
            [edge("u", 1, "sat", 1), edge("sat", 1, "dz", 1), edge("dz", 1, "o", 1)])
        if not HAVE_LUA:
            self.skipTest("lupa not installed")
        cases = {2.0: 0.05, 0.6: 0.0, 0.55: 0.0, -1.0: -1.0, 0.75: 0.05}
        # u=2.0 -> sat 0.75 -> deadzone(0.5..0.7) = 0.75 - 0.7 = 0.05
        # u=-1  -> sat -0.5 -> deadzone = -0.5 - 0.5 = -1.0
        for uval, expected in cases.items():
            got = _run_lua(lua, [(0.0, {1: uval})])[0][0][0]
            self.assertAlmostEqual(got, expected, msg="u=%s" % uval)

    def test_unit_delay_feedback(self):
        lua = self._compile(
            [("u", "Inport", {"Port": '"1"', "Ports": "[1, 1]"}),
             ("g", "Gain", {"Ports": "[1, 1]", "Gain": '"2"'}),
             ("sum", "Sum", {"Ports": "[2, 1]", "Inputs": '"+-"'}),
             ("ud", "UnitDelay", {"Ports": "[1, 1]", "InitialCondition": '"0"'}),
             ("o1", "Outport", {"Port": '"1"', "Ports": "[1, 1]"}),
             ("o2", "Outport", {"Port": '"2"', "Ports": "[1, 1]"})],
            [edge("u", 1, "sum", 1), edge("sum", 1, "ud", 1), edge("ud", 1, "g", 1),
             edge("g", 1, "sum", 2), edge("sum", 1, "o1", 1), edge("ud", 1, "o2", 1)])
        if not HAVE_LUA:
            self.skipTest("lupa not installed")
        us = [1.0, 1.0, 0.0]
        res = _run_lua(lua, [(0.01 * k, {1: uk}) for k, uk in enumerate(us)])
        y = 0.0
        for k, uk in enumerate(us):
            s = uk - 2.0 * y
            self.assertAlmostEqual(res[k][0][0], s, msg="step %d out1" % k)
            self.assertAlmostEqual(res[k][1][0], y, msg="step %d out2" % k)
            y = s

    def test_logic_relational_switch(self):
        lua = self._compile(
            [("u", "Inport", {"Port": '"1"', "Ports": "[1, 1]"}),
             ("c", "Constant", {"Ports": "[0, 1]", "Value": '"0.5"'}),
             ("rel", "RelOp", {"Ports": "[2, 1]", "Operator": '">="'}),
             ("not1", "Logic", {"Ports": "[1, 1]", "Operator": '"NOT"'}),
             ("k1", "Constant", {"Ports": "[0, 1]", "Value": '"10"'}),
             ("k2", "Constant", {"Ports": "[0, 1]", "Value": '"-10"'}),
             ("sw", "Switch", {"Ports": "[3, 1]", "Criteria": '"u2 >= Threshold"', "Threshold": '"0.25"'}),
             ("o1", "Outport", {"Port": '"1"', "Ports": "[1, 1]"}),
             ("o2", "Outport", {"Port": '"2"', "Ports": "[1, 1]"})],
            [edge("u", 1, "rel", 1), edge("c", 1, "rel", 2),
             edge("rel", 1, "not1", 1),
             edge("rel", 1, "o1", 1),
             edge("k1", 1, "sw", 1), edge("u", 1, "sw", 2), edge("k2", 1, "sw", 3),
             edge("sw", 1, "o2", 1)])
        if not HAVE_LUA:
            self.skipTest("lupa not installed")
        # switch control = u, threshold 0.25: u=0.2 -> -10, u=0.9 -> +10
        res = _run_lua(lua, [(0.0, {1: 0.2}), (0.01, {1: 0.9})])
        self.assertAlmostEqual(res[0][0][0], 0.0)
        self.assertAlmostEqual(res[0][1][0], -10.0)
        self.assertAlmostEqual(res[1][0][0], 1.0)
        self.assertAlmostEqual(res[1][1][0], 10.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
