"""Command line interface for simulink2lua."""
from __future__ import annotations

import argparse
import os
import re
import sys
from typing import Dict, List, Optional

from .codegen import VERSION, LuaGenerator
from .errors import SimulinkLuaError
from .matlab_expr import ExprError, coerce
from .model import find_scope_system, load_model
from .netlist import flatten

_DEFINE_RE = re.compile(r"^[A-Za-z_]\w*$")


def parse_defines(items: Optional[List[str]]) -> Dict[str, object]:
    env: Dict[str, object] = {}
    for item in items or []:
        if "=" not in item:
            raise ValueError("--define expects NAME=VALUE, got %r" % item)
        name, val = item.split("=", 1)
        name = name.strip()
        if not _DEFINE_RE.match(name):
            raise ValueError("invalid --define name %r" % name)
        try:
            env[name] = coerce(val.strip(), env)
        except ExprError as exc:
            raise ValueError("invalid value in --define %s=%s: %s" % (name, val, exc))
    return env


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="simulink2lua",
        description="Compile a Simulink model (or one of its subsystems) into a Lua function.",
        epilog=(
            "examples:\n"
            "  python -m simulink2lua plant.mdl\n"
            "  python -m simulink2lua plant.mdl -s Controller -o controller.lua\n"
            "  python -m simulink2lua plant.slx --define Kp=2.5 --print-netlist\n"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument("model", nargs="?", help="path to a .mdl or .slx model file")
    p.add_argument("-o", "--output", help="output .lua file (default: <model>.lua)")
    p.add_argument("-s", "--subsystem", default=None,
                   help="compile only this subsystem (path like 'Plant/Controller' or a unique block name)")
    p.add_argument("--func-name", default="", metavar="NAME",
                   help="name of the generated Lua function (default: scope name)")
    p.add_argument("-D", "--define", action="append", metavar="NAME=VALUE", default=[],
                   help="define a MATLAB symbol used in block parameters (repeatable), e.g. -D Kp=2.5")
    p.add_argument("--print-netlist", action="store_true",
                   help="print the flattened block netlist and exit")
    p.add_argument("--check", action="store_true",
                   help="compile and report problems without writing the output file")
    p.add_argument("-q", "--quiet", action="store_true", help="suppress the success summary")
    p.add_argument("--version", action="version", version="simulink2lua " + VERSION)
    return p


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.model is None:
        parser.error("the following arguments are required: model")
    try:
        env = parse_defines(args.define)
        root = load_model(args.model)
        scope_system, scope_path = find_scope_system(root, args.subsystem)
        flat = flatten(root, scope_system, scope_path, source=args.model, env=env)

        for msg in flat.warnings:
            print("warning: %s" % msg, file=sys.stderr)

        if args.print_netlist:
            print(flat.describe())
            return 0

        gen = LuaGenerator(flat, env=env,
                           source_label=os.path.basename(args.model))
        lua = gen.generate(func_name=args.func_name)

        if args.check:
            if not args.quiet:
                print("ok: %s%s -> %d blocks, %d inputs, %d outputs"
                      % (os.path.basename(args.model),
                         " [" + scope_path + "]" if scope_path else "",
                         len(flat.blocks), flat.n_inputs, len(flat.outputs)))
            return 0

        out_path = args.output
        if not out_path:
            stem, _ = os.path.splitext(args.model)
            out_path = stem + ".lua"
        out_dir = os.path.dirname(os.path.abspath(out_path))
        if not os.path.isdir(out_dir):
            raise ValueError("output directory does not exist: %s" % out_dir)
        with open(out_path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(lua)
        if not args.quiet:
            print("compiled %s%s -> %s  (%d blocks, %d in, %d out, %d lines)"
                  % (os.path.basename(args.model),
                     " [" + scope_path + "]" if scope_path else "",
                     out_path, len(flat.blocks), flat.n_inputs, len(flat.outputs),
                     lua.count("\n")))
        return 0
    except SimulinkLuaError as exc:
        print("error: %s" % exc, file=sys.stderr)
        return 1
    except (ValueError, OSError) as exc:
        print("error: %s" % exc, file=sys.stderr)
        return 1


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
