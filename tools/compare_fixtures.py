"""Ad-hoc comparison harness: compile a fixture and diff against Simulink reference data."""
import csv
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from lupa import LuaRuntime  # noqa: E402
from simulink2lua import compile_model  # noqa: E402
from simulink2lua.errors import SimulinkLuaError  # noqa: E402

FIX = os.path.join(ROOT, "tests", "fixtures")


def read_csv(path):
    rows = []
    with open(path, newline="", encoding="utf-8") as fh:
        for row in csv.reader(fh):
            if row and row[0].strip():
                rows.append([float(x) for x in row])
    return rows


def run(lua_source, tvals, rows, dt=0.01):
    lua = LuaRuntime()
    module = lua.execute(lua_source)
    mdl = module.new(lua.table(dt=dt))
    outs = []
    for t, u in zip(tvals, rows):
        args = list(u)
        y = mdl.step(mdl, lua.table(*args), t)
        ports = []
        for i in range(1, len(y) + 1):
            arr = y[i]
            ports.append([float(arr[j]) for j in range(1, len(arr) + 1)])
        outs.append(ports)
    return outs


def check(name, path, in_rows, ref, show=6):
    try:
        lua = compile_model(path, dt=0.01)
    except SimulinkLuaError as exc:
        print(f"{name}: COMPILE ERROR: {exc}")
        return
    tvals = [r[0] for r in ref]
    urows = [r[1:] for r in in_rows] if in_rows else [[] for _ in ref]
    got = run(lua, tvals, urows)
    worst = 0.0
    worst_info = None
    for k, (row, ports) in enumerate(zip(ref, got)):
        exp = row[1:]
        flat = [v for p in ports for v in p]
        if len(flat) != len(exp):
            print(f"{name}: WIDTH MISMATCH at step {k}: got {len(flat)} expected {len(exp)}")
            return
        for j, (a, b) in enumerate(zip(flat, exp)):
            d = abs(a - b)
            if d > worst:
                worst = d
                worst_info = (k, j, a, b)
    print(f"{name}: max abs diff {worst:.3e}  at {worst_info}")
    # per-column max diff for diagnostics
    ncol = len(ref[0]) - 1
    for j in range(ncol):
        col_worst = 0.0
        col_at = None
        for k in range(len(ref)):
            flat = [v for p in got[k] for v in p]
            d = abs(flat[j] - ref[k][1 + j])
            if d > col_worst:
                col_worst = d
                col_at = (k, flat[j], ref[k][1 + j])
        if col_worst > 1e-9:
            print(f"    col {j + 1}: {col_worst:.3e} at step {col_at[0]} got {col_at[1]!r} ref {col_at[2]!r}")


def main():
    names = sys.argv[1:] or sorted({f.split("_ref.csv")[0] for f in os.listdir(FIX) if f.endswith("_ref.csv")})
    for stem in names:
        ref_path = os.path.join(FIX, stem + "_ref.csv")
        in_path = os.path.join(FIX, stem + "_in.csv")
        if not os.path.exists(ref_path):
            print(f"{stem}: no ref data")
            continue
        ref = read_csv(ref_path)
        in_rows = read_csv(in_path) if os.path.exists(in_path) else []
        for ext in (".mdl", ".slx"):
            p = os.path.join(FIX, stem + ext)
            if os.path.exists(p):
                check(stem + ext, p, in_rows, ref)


if __name__ == "__main__":
    main()
