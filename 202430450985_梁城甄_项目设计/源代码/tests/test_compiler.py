"""核心功能测试：.mdl 解析、子系统展平、拓扑排序/代数环检测、Lua 生成与 CLI。

运行：在 源代码/ 目录下执行  python -m unittest discover -s tests -v
"""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from compiler import (  # noqa: E402
    AlgebraicLoopError, CompileError, build_system, compile_model,
    flatten_model, topo_order,
)
from mdl_parser import Node, ParseError, parse_mdl  # noqa: E402

try:
    from lupa import LuaRuntime
    HAS_LUA = True
except ImportError:  # pragma: no cover - lupa 仅用于运行生成的 Lua
    HAS_LUA = False


# ---------------------------------------------------------------------------
# .mdl 文本构造小工具（测试数据）
# ---------------------------------------------------------------------------

def _fmt(value):
    if isinstance(value, str):
        return value if value.startswith('"') else '"%s"' % value
    if isinstance(value, bool):
        return "on" if value else "off"
    if isinstance(value, (int, float)):
        return repr(value)
    if isinstance(value, (list, tuple)):
        return "[" + ", ".join(_fmt(v) for v in value) + "]"
    raise TypeError(value)


def block(name, btype, ports=None, inner=None, **params):
    p = {}
    if ports is not None:
        p["Ports"] = list(ports)
    p.update(params)
    return (name, btype, p, inner)


def line(src, sport, dst, dport):
    return (src, sport, dst, dport)


def _system_body(name, blocks, lines, indent):
    sp = " " * indent
    out = ['%sName "%s"' % (sp, name)]
    for bname, btype, params, inner in blocks:
        out += ["%sBlock {" % sp, "%s  BlockType %s" % (sp, btype), '%s  Name "%s"' % (sp, bname)]
        for key, val in params.items():
            out.append("%s  %s %s" % (sp, key, _fmt(val)))
        if inner is not None:
            out.append("%s  System {" % sp)
            out += _system_body(bname, inner[0], inner[1], indent + 4)
            out.append("%s  }" % sp)
        out.append("%s}" % sp)
    for src, sport, dst, dport in lines:
        out += [
            "%sLine {" % sp,
            '%s  SrcBlock "%s"' % (sp, src),
            "%s  SrcPort %d" % (sp, sport),
            '%s  DstBlock "%s"' % (sp, dst),
            "%s  DstPort %d" % (sp, dport),
            "%s}" % sp,
        ]
    return out


def mdl(name, blocks, lines):
    out = ["Model {", '  Name "%s"' % name, "  System {"]
    out += _system_body(name, blocks, lines, 4)
    out += ["  }", "}"]
    return "\n".join(out) + "\n"


# ---- 测试模型 -------------------------------------------------------------

def model_unit_delay():
    """y[n] = 状态；状态更新：u[n] - 0.5*y[n]。"""
    return mdl("ud", [
        block("u", "Inport", (1, 1), Port=1),
        block("sum", "Sum", (2, 1), Inputs="++"),
        block("g", "Gain", (1, 1), Gain=-0.5),
        block("ud", "UnitDelay", (1, 1), InitialCondition=0.5),
        block("o", "Outport", (1, 1), Port=1),
    ], [
        line("u", 1, "sum", 1),
        line("ud", 1, "g", 1),
        line("g", 1, "sum", 2),
        line("sum", 1, "ud", 1),
        line("ud", 1, "o", 1),
    ])


def model_integrator():
    """u -> Gain 2 -> Integrator(0.3) -> Saturation[-1, 1] -> y。"""
    return mdl("integ", [
        block("u", "Inport", (1, 1), Port=1),
        block("k", "Gain", (1, 1), Gain=2),
        block("i", "Integrator", (1, 1), InitialCondition=0.3),
        block("sat", "Saturation", (1, 1), UpperLimit=1, LowerLimit=-1),
        block("o", "Outport", (1, 1), Port=1),
    ], [
        line("u", 1, "k", 1),
        line("k", 1, "i", 1),
        line("i", 1, "sat", 1),
        line("sat", 1, "o", 1),
    ])


def model_sources():
    """Step 与 Sum/Product：Out1=step, Out2=u-step, Out3=step*(u-step)。"""
    return mdl("src", [
        block("u", "Inport", (1, 1), Port=1),
        block("step", "Step", (0, 1), Time=0.02, Before=0, After=1.5),
        block("sum", "Sum", (2, 1), Inputs="+-"),
        block("prod", "Product", (2, 1), Inputs="**"),
        block("o1", "Outport", (1, 1), Port=1),
        block("o2", "Outport", (1, 1), Port=2),
        block("o3", "Outport", (1, 1), Port=3),
    ], [
        line("u", 1, "sum", 1),
        line("step", 1, "sum", 2),
        line("step", 1, "prod", 1),
        line("sum", 1, "prod", 2),
        line("step", 1, "o1", 1),
        line("sum", 1, "o2", 1),
        line("prod", 1, "o3", 1),
    ])


def model_subsystem():
    """根系统含一个子系统 Ctrl：x -> Gain 3 -> Integrator(1) -> Outport。"""
    inner_blocks = [
        block("x", "Inport", (1, 1), Port=1),
        block("k", "Gain", (1, 1), Gain=3),
        block("i", "Integrator", (1, 1), InitialCondition=1),
        block("y", "Outport", (1, 1), Port=1),
    ]
    inner_lines = [
        line("x", 1, "k", 1),
        line("k", 1, "i", 1),
        line("i", 1, "y", 1),
    ]
    return mdl("sub", [
        block("u", "Inport", (1, 1), Port=1),
        block("Ctrl", "SubSystem", (1, 1), inner=(inner_blocks, inner_lines)),
        block("o", "Outport", (1, 1), Port=1),
    ], [
        line("u", 1, "Ctrl", 1),
        line("Ctrl", 1, "o", 1),
    ])


def model_nested_subsystem():
    """两级嵌套：Outer 内的 Inner 含 Gain 2。"""
    inner2 = (
        [
            block("a", "Inport", (1, 1), Port=1),
            block("g", "Gain", (1, 1), Gain=2),
            block("b", "Outport", (1, 1), Port=1),
        ],
        [line("a", 1, "g", 1), line("g", 1, "b", 1)],
    )
    outer = (
        [
            block("x", "Inport", (1, 1), Port=1),
            block("Inner", "SubSystem", (1, 1), inner=inner2),
            block("y", "Outport", (1, 1), Port=1),
        ],
        [line("x", 1, "Inner", 1), line("Inner", 1, "y", 1)],
    )
    return mdl("nested", [
        block("u", "Inport", (1, 1), Port=1),
        block("Outer", "SubSystem", (1, 1), inner=outer),
        block("o", "Outport", (1, 1), Port=1),
    ], [line("u", 1, "Outer", 1), line("Outer", 1, "o", 1)])


def model_algebraic_loop():
    """s 与 g 两个直通块构成代数环：s = u + g，g = 0.5*s。"""
    return mdl("loop", [
        block("u", "Inport", (1, 1), Port=1),
        block("s", "Sum", (2, 1), Inputs="++"),
        block("g", "Gain", (1, 1), Gain=0.5),
        block("o", "Outport", (1, 1), Port=1),
    ], [
        line("u", 1, "s", 1),
        line("s", 1, "g", 1),
        line("g", 1, "s", 2),
        line("g", 1, "o", 1),
    ])


# ---------------------------------------------------------------------------
# Lua 执行辅助
# ---------------------------------------------------------------------------

def _new(lua, module, **params):
    return module.new(lua.table(**params) if params else lua.table())


def _step(mdl, lua, inputs=None, t=None):
    u = lua.table(*[float(x) for x in inputs]) if inputs else lua.table()
    y = mdl.step(mdl, u, t)
    return [float(y[i]) for i in range(1, len(y) + 1)]


# ---------------------------------------------------------------------------
# 1. 解析器测试
# ---------------------------------------------------------------------------
class TestMdlParser(unittest.TestCase):
    def test_parse_tree(self):
        root = parse_mdl(model_sources())
        self.assertIsInstance(root, Node)
        self.assertEqual(root.kind, "Model")
        self.assertEqual(root.get("Name"), "src")
        system = root.get("System")
        blocks = system.all("Block")
        self.assertEqual(len(blocks), 7)
        by_name = {b.get("Name"): b for b in blocks}
        self.assertEqual(by_name["step"].get("BlockType"), "Step")
        self.assertEqual(by_name["sum"].get("Ports"), [2.0, 1.0])
        self.assertEqual(by_name["sum"].get("Inputs"), "+-")
        self.assertEqual(len(system.all("Line")), 7)

    def test_comments_escaped_quotes_and_arrays(self):
        text = "\n".join([
            "# 以 # 开头的注释行",
            "Model {",
            '  Name "a ""b"" c"',
            "  System {",
            '    Name "s"',
            "    Block {",
            "      BlockType Constant",
            '      Name "c"',
            "      Value [1, 2]",
            '      Note "hello # world"',
            "    }",
            "  }",
            "}",
        ])
        root = parse_mdl(text)
        self.assertEqual(root.get("Name"), 'a "b" c')
        blk = root.get("System").all("Block")[0]
        self.assertEqual(blk.get("Value"), [1.0, 2.0])
        self.assertEqual(blk.get("Note"), "hello # world")

    def test_unclosed_brace_raises_parse_error(self):
        with self.assertRaises(ParseError):
            parse_mdl('Model {\n  Name "x"\n')

    def test_unterminated_string_raises_parse_error(self):
        with self.assertRaises(ParseError):
            parse_mdl('Model {\n  Name "abc\n}\n')


# ---------------------------------------------------------------------------
# 2. 展平 + 拓扑排序 + 代数环检测（TDD 核心功能）
# ---------------------------------------------------------------------------
class TestFlattenAndSchedule(unittest.TestCase):
    def test_flatten_nested_subsystems(self):
        system = build_system(model_nested_subsystem())
        flat = flatten_model(system)
        self.assertEqual(flat.n_inputs, 1)
        self.assertEqual(len(flat.outputs), 1)
        self.assertEqual([fb.path for fb in flat.blocks], ["Outer/Inner/g"])
        g = flat.blocks[0]
        self.assertEqual(g.inputs, [("in", 0)])
        self.assertEqual(flat.outputs, [("blk", g.id, 0)])

    def test_flatten_subsystem_scope_selection(self):
        system = build_system(model_subsystem())
        flat = flatten_model(system, subsystem="Ctrl")
        self.assertEqual(flat.n_inputs, 1)
        self.assertEqual(len(flat.outputs), 1)
        self.assertEqual(sorted(fb.path for fb in flat.blocks), ["Ctrl/i", "Ctrl/k"])
        k = next(fb for fb in flat.blocks if fb.path == "Ctrl/k")
        integ = next(fb for fb in flat.blocks if fb.path == "Ctrl/i")
        self.assertEqual(k.inputs, [("in", 0)])
        self.assertEqual(integ.inputs, [("blk", k.id, 0)])
        self.assertEqual(flat.outputs, [("blk", integ.id, 0)])

    def test_subsystem_not_found_lists_available(self):
        system = build_system(model_subsystem())
        with self.assertRaises(CompileError) as ctx:
            flatten_model(system, subsystem="NoSuch")
        message = str(ctx.exception)
        self.assertIn("NoSuch", message)
        self.assertIn("Ctrl", message)

    def test_topo_order_respects_dependencies(self):
        flat = flatten_model(build_system(model_sources()))
        ordered = topo_order(flat)
        pos = {fb.path: idx for idx, fb in enumerate(ordered)}
        self.assertEqual(len(ordered), len(flat.blocks))
        # 每个直通块的输入来源必须排在它前面
        for fb in flat.blocks:
            if fb.btype in ("Sum", "Product", "Gain", "Saturation"):
                for drv in fb.inputs:
                    if drv and drv[0] == "blk":
                        src = next(b for b in flat.blocks if b.id == drv[1])
                        self.assertLess(pos[src.path], pos[fb.path])

    def test_algebraic_loop_raises_with_block_names(self):
        flat = flatten_model(build_system(model_algebraic_loop()))
        with self.assertRaises(AlgebraicLoopError) as ctx:
            topo_order(flat)
        message = str(ctx.exception)
        self.assertIn("代数环", message)
        self.assertIn("g", message)
        self.assertIn("s", message)

    def test_stateful_block_breaks_feedback_loop(self):
        flat = flatten_model(build_system(model_unit_delay()))
        ordered = topo_order(flat)
        # 叶子块：sum、g、ud（Inport/Outport 只是边界，不进入网表）
        self.assertEqual(len(ordered), 3)

    def test_unknown_block_rejected(self):
        text = mdl("bad", [
            block("u", "Inport", (1, 1), Port=1),
            block("f", "MATLABFunction", (1, 1)),
            block("o", "Outport", (1, 1), Port=1),
        ], [line("u", 1, "f", 1), line("f", 1, "o", 1)])
        with self.assertRaises(CompileError) as ctx:
            compile_model(text)
        message = str(ctx.exception)
        self.assertIn("MATLABFunction", message)
        self.assertIn("f", message)

    def test_bad_numeric_parameter_rejected(self):
        text = mdl("badp", [
            block("u", "Inport", (1, 1), Port=1),
            block("k", "Gain", (1, 1), Gain="abc"),
            block("o", "Outport", (1, 1), Port=1),
        ], [line("u", 1, "k", 1), line("k", 1, "o", 1)])
        with self.assertRaises(CompileError) as ctx:
            compile_model(text)
        message = str(ctx.exception)
        self.assertIn("Gain", message)
        self.assertIn("abc", message)


# ---------------------------------------------------------------------------
# 3. 生成 Lua 的端到端行为（需要 lupa 执行 Lua）
# ---------------------------------------------------------------------------
@unittest.skipUnless(HAS_LUA, "需要安装 lupa 才能执行生成的 Lua")
class TestGeneratedLua(unittest.TestCase):
    def _run_steps(self, text, steps, dt=0.01, **new_params):
        lua = LuaRuntime(unpack_returned_tuples=False)
        module = lua.execute(compile_model(text, dt=dt))
        params = {"dt": dt}
        params.update(new_params)
        model = _new(lua, module, **params)
        return [_step(model, lua, us, t) for t, us in steps]

    def test_generated_code_is_plain_lua(self):
        src = compile_model(model_unit_delay())
        self.assertIn("function M:step(u, t)", src)
        self.assertIn("return M", src)
        self.assertNotIn("require", src)

    def test_unit_delay_feedback(self):
        # y[k] = 状态；下一状态 = u - 0.5*y
        out = self._run_steps(model_unit_delay(), [
            (0.0, [1.0]), (0.01, [1.0]), (0.02, [0.0]),
        ])
        self.assertAlmostEqual(out[0][0], 0.5)
        self.assertAlmostEqual(out[1][0], 0.75)
        self.assertAlmostEqual(out[2][0], 0.625)

    def test_integrator_gain_saturation(self):
        # dt=0.1：s += 0.1 * 2 * u，输出 clamp(s, -1, 1)
        out = self._run_steps(model_integrator(), [
            (0.0, [1.0]), (0.1, [5.0]), (0.2, [0.0]),
        ], dt=0.1)
        self.assertAlmostEqual(out[0][0], 0.3)
        self.assertAlmostEqual(out[1][0], 0.5)
        self.assertAlmostEqual(out[2][0], 1.0)

    def test_step_sum_product(self):
        out = self._run_steps(model_sources(), [
            (0.0, [2.0]), (0.02, [2.0]), (0.04, [0.5]),
        ])
        self.assertEqual(out[0], [0.0, 2.0, 0.0])
        self.assertAlmostEqual(out[1][0], 1.5)
        self.assertAlmostEqual(out[1][1], 0.5)
        self.assertAlmostEqual(out[1][2], 0.75)
        self.assertAlmostEqual(out[2][0], 1.5)
        self.assertAlmostEqual(out[2][1], -1.0)
        self.assertAlmostEqual(out[2][2], -1.5)

    def test_subsystem_selection_end_to_end(self):
        lua = LuaRuntime(unpack_returned_tuples=False)
        module = lua.execute(compile_model(model_subsystem(), subsystem="Ctrl", dt=0.5))
        model = _new(lua, module)
        y0 = _step(model, lua, [2.0], 0.0)
        y1 = _step(model, lua, [0.0], 0.5)
        self.assertEqual(y0, [1.0])
        self.assertAlmostEqual(y1[0], 4.0)

    def test_dt_override_auto_time_and_reset(self):
        lua = LuaRuntime(unpack_returned_tuples=False)
        module = lua.execute(compile_model(model_integrator()))
        model = _new(lua, module, dt=0.25)
        # 不传 t：自动按 dt 推进（0, 0.25, ...），s = 0.3 + 0.25*2*u
        self.assertAlmostEqual(_step(model, lua, [1.0])[0], 0.3)
        self.assertAlmostEqual(_step(model, lua, [1.0])[0], 0.8)
        model.reset(model)  # lupa 中以普通函数方式调用 Lua 冒号方法
        self.assertAlmostEqual(_step(model, lua, [1.0])[0], 0.3)


# ---------------------------------------------------------------------------
# 4. 命令行入口测试
# ---------------------------------------------------------------------------
class TestCli(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="sim2lua_")

    def tearDown(self):
        self.tmp.cleanup()

    def _run(self, *args):
        env = dict(os.environ, PYTHONIOENCODING="utf-8")
        return subprocess.run(
            [sys.executable, str(ROOT / "main.py"), *args],
            cwd=str(ROOT), capture_output=True, text=True,
            encoding="utf-8", errors="replace", env=env,
        )

    def test_cli_compiles_example(self):
        example = ROOT / "examples" / "tank.mdl"
        if not example.is_file():
            self.skipTest("示例模型不存在")
        out = Path(self.tmp.name) / "tank.lua"
        res = self._run(str(example), "-o", str(out))
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertTrue(out.is_file())
        lua = out.read_text(encoding="utf-8")
        self.assertIn("function M:step(u, t)", lua)
        self.assertIn("return M", lua)

    def test_cli_subsystem_option(self):
        model = Path(self.tmp.name) / "sub.mdl"
        model.write_text(model_subsystem(), encoding="utf-8")
        out = Path(self.tmp.name) / "ctrl.lua"
        res = self._run(str(model), "-s", "Ctrl", "-o", str(out))
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertTrue(out.is_file())

    def test_cli_missing_file(self):
        res = self._run(str(Path(self.tmp.name) / "nope.mdl"))
        self.assertEqual(res.returncode, 1)
        self.assertIn("找不到", res.stderr)

    def test_cli_algebraic_loop_message(self):
        model = Path(self.tmp.name) / "loop.mdl"
        model.write_text(model_algebraic_loop(), encoding="utf-8")
        res = self._run(str(model))
        self.assertEqual(res.returncode, 1)
        self.assertIn("代数环", res.stderr)

    def test_cli_help(self):
        res = self._run("--help")
        self.assertEqual(res.returncode, 0)
        self.assertIn("usage", res.stdout.lower())


if __name__ == "__main__":
    unittest.main(verbosity=2)
