"""Tests for the GUI-agnostic request layer used by the Tk interface."""
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from simulink2lua.errors import SimulinkLuaError  # noqa: E402
from simulink2lua.gui_core import parse_defines_text, run_request  # noqa: E402

TANK = os.path.join(ROOT, "examples", "tank.mdl")


class TestParseDefinesText(unittest.TestCase):
    def test_comma_and_newline_separators(self):
        self.assertEqual(parse_defines_text("Kp=2.5, Ki=0.1\nGain=2"),
                         {"Kp": 2.5, "Ki": 0.1, "Gain": 2.0})

    def test_empty_text(self):
        self.assertEqual(parse_defines_text(""), {})
        self.assertEqual(parse_defines_text("  \n "), {})

    def test_comma_inside_matrix_value_is_not_a_separator(self):
        env = parse_defines_text("K=[1,2]")
        self.assertEqual(list(env), ["K"])

    def test_bad_definition_raises_value_error(self):
        with self.assertRaises(ValueError):
            parse_defines_text("Kp")
        with self.assertRaises(ValueError):
            parse_defines_text("1abc=2")


class TestRunRequest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = tmp.name

    def test_compile_writes_file_and_returns_same_lua(self):
        out = os.path.join(self.tmp, "tank.lua")
        res = run_request(TANK, output=out)
        self.assertEqual(res.mode, "compile")
        self.assertEqual(res.output_path, out)
        self.assertEqual(res.warnings, [])
        with open(out, encoding="utf-8", newline="") as fh:
            self.assertEqual(fh.read(), res.lua)
        self.assertIn("M.new", res.lua)
        self.assertIn("function Model:step", res.lua)
        self.assertIn("setmetatable(M, {", res.lua)  # functional callable facade
        self.assertIn("function M.reset()", res.lua)
        self.assertIn("tank.mdl", res.summary)
        self.assertIn("9 个模块", res.summary)
        self.assertRegex(res.summary, r"\d+ 行")

    def test_compile_default_output_next_to_model(self):
        model = os.path.join(self.tmp, "tank.mdl")
        with open(TANK, encoding="utf-8") as src, open(model, "w", encoding="utf-8") as dst:
            dst.write(src.read())
        res = run_request(model, output="")
        self.assertEqual(res.output_path, os.path.join(self.tmp, "tank.lua"))
        self.assertTrue(os.path.isfile(os.path.join(self.tmp, "tank.lua")))

    def test_flat_style_generates_plain_function(self):
        out = os.path.join(self.tmp, "flat.lua")
        res = run_request(TANK, output=out, style="flat", func_name="MyModel")
        self.assertIn("style        : flat function", res.lua)
        self.assertIn("function MyModel(", res.lua)
        self.assertIn("M.fn = MyModel", res.lua)
        self.assertNotIn("function Model:step", res.lua)
        self.assertIn("平铺函数", res.summary)
        self.assertIn("function MyModel(", open(out, encoding="utf-8").read())

    def test_flat_style_default_name(self):
        res = run_request(TANK, output="", mode="check", style="flat")
        self.assertRegex(res.lua, r"function \w+\(")  # 有具名平铺函数
        self.assertNotIn("function Model:step", res.lua)

    def test_unknown_style_raises(self):
        with self.assertRaises(ValueError):
            run_request(TANK, output="", mode="check", style="bogus")

    def test_check_does_not_write_file(self):
        out = os.path.join(self.tmp, "should_not_exist.lua")
        res = run_request(TANK, output=out, mode="check")
        self.assertIsNone(res.output_path)
        self.assertFalse(os.path.exists(out))
        self.assertIn("未写入文件", res.summary)
        self.assertEqual(res.lua, run_request(TANK, output="", mode="check").lua)
        self.assertIn("function Model:step", res.lua)

    def test_netlist_mode(self):
        res = run_request(TANK, mode="netlist")
        self.assertIsNone(res.lua)
        self.assertIsNone(res.output_path)
        self.assertIn("blocks: 9", res.netlist)
        self.assertIn("scope: <root model>", res.netlist)
        self.assertIn("9 个模块", res.summary)

    def test_subsystem_selection(self):
        out = os.path.join(self.tmp, "ctrl.lua")
        full = run_request(TANK, output="", mode="check").lua
        res = run_request(TANK, subsystem="Controller", output=out)
        self.assertIn("[Controller]", res.summary)
        self.assertIn("7 个模块", res.summary)
        self.assertLess(len(res.lua), len(full))
        self.assertTrue(os.path.isfile(out))

    def test_defines_text_is_accepted_in_check_mode(self):
        res = run_request(TANK, defines="Kp=2.5, Ki=0.1", output="", mode="check")
        self.assertIn("function Model:step", res.lua)
        self.assertIsNone(res.output_path)

    def test_bad_inputs_raise_value_error(self):
        with self.assertRaises(ValueError):
            run_request("")
        with self.assertRaises(ValueError):
            run_request(os.path.join(self.tmp, "missing.mdl"))
        for dt in (0, -0.5, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                run_request(TANK, dt=dt, mode="check")
        with self.assertRaises(ValueError):
            run_request(TANK, output=os.path.join(self.tmp, "no_dir", "x.lua"))
        with self.assertRaises(ValueError):
            run_request(TANK, mode="bogus")
        with self.assertRaises(ValueError):
            run_request(TANK, defines="Kp", mode="check")

    def test_model_error_propagates_and_leaves_no_file(self):
        bad = os.path.join(self.tmp, "bad.mdl")
        with open(bad, "w", encoding="utf-8") as fh:
            fh.write('Model {\n  Name "bad"\n  System {\n    Name "bad"\n')
        out = os.path.join(self.tmp, "bad.lua")
        with self.assertRaises(SimulinkLuaError):
            run_request(bad, output=out)
        self.assertFalse(os.path.exists(out))


if __name__ == "__main__":
    unittest.main(verbosity=2)
