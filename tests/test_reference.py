"""Integration tests: compare generated Lua against real Simulink simulations.

The files in ``tests/fixtures`` were produced by MATLAB R2024b /
Simulink (see ``tools/make_fixtures.m``):

  fx_<name>.slx / .mdl   the model saved by Simulink in both container formats
  fx_<name>_in.csv       external input matrix  [t, u1, u2]
  fx_<name>_ref.csv      reference outport data [t, y1, y2, ...]

Each fixture is compiled, executed through the Lua runtime (lupa) and compared
sample by sample with the Simulink reference trajectory.
"""
import csv
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from simulink2lua import compile_model  # noqa: E402
from _flat import HAVE_LUA, load, ports  # noqa: E402

FIX = os.path.join(ROOT, "tests", "fixtures")
DT = 0.01


def _read_csv(path):
    rows = []
    with open(path, newline="", encoding="utf-8") as fh:
        for row in csv.reader(fh):
            if row and row[0].strip():
                rows.append([float(x) for x in row])
    return rows


def _run_lua(lua_source, ref_rows, in_rows):
    # Seed the clock one step before the first reference sample so dt=DT on
    # the first recorded call (Simulink ode1 uses a fixed DT from step one).
    _, fn = load(lua_source, seed_t=ref_rows[0][0] - DT)
    outputs = []
    for k, row in enumerate(ref_rows):
        t = row[0]
        u = in_rows[k][1:] if in_rows else []
        outputs.append(ports(fn(t, *u)))
    return outputs


def _stems():
    if not os.path.isdir(FIX):
        return []
    stems = []
    for name in sorted(os.listdir(FIX)):
        if name.endswith("_ref.csv") and name.startswith("fx_"):
            stems.append(name[: -len("_ref.csv")])
    return stems


class TestSimulinkReference(unittest.TestCase):
    maxDiff = None

    def _check(self, stem, ext):
        ref_path = os.path.join(FIX, stem + "_ref.csv")
        model_path = os.path.join(FIX, stem + ext)
        if not (os.path.exists(ref_path) and os.path.exists(model_path)):
            self.skipTest("fixture %s%s not available" % (stem, ext))
        if not HAVE_LUA:
            self.skipTest("lupa is not installed")
        in_path = os.path.join(FIX, stem + "_in.csv")
        ref = _read_csv(ref_path)
        in_rows = _read_csv(in_path) if os.path.exists(in_path) else []
        lua = compile_model(model_path)
        got = _run_lua(lua, ref, in_rows)
        self.assertEqual(len(got), len(ref))
        worst = 0.0
        worst_at = None
        for k, (row, ports) in enumerate(zip(ref, got)):
            exp = row[1:]
            flat = [v for p in ports for v in p]
            self.assertEqual(len(flat), len(exp),
                             "%s: output width mismatch at step %d" % (stem, k))
            for j, (a, b) in enumerate(zip(flat, exp)):
                err = abs(a - b) / max(1.0, abs(b))
                if err > worst:
                    worst = err
                    worst_at = (k, j + 1, a, b)
        if worst > 1e-8:  # exact matches (worst == 0) have no worst_at location
            self.fail(
                "%s%s differs from Simulink: worst relative error %.3e at step %s col %s "
                "(got %.12g, expected %.12g)" % ((stem, ext, worst) + worst_at))


def _make_test(stem, ext):
    def test(self):
        self._check(stem, ext)
    return test


for _stem in _stems():
    for _ext in (".mdl", ".slx"):
        _name = "test_%s_%s" % (_stem, _ext.lstrip("."))
        setattr(TestSimulinkReference, _name, _make_test(_stem, _ext))


if __name__ == "__main__":
    unittest.main(verbosity=2)
