#!/usr/bin/env python3
"""命令行入口：把 Simulink 模型 (.mdl 文本格式) 或其中的子系统编译成 Lua 模块。

用法示例：
    python main.py examples/tank.mdl
    python main.py examples/tank.mdl -s Controller -o controller.lua
    python main.py examples/tank.mdl --dt 0.01 -o tank.lua
"""
import argparse
import sys
from pathlib import Path

from compiler import CompileError, compile_model


def build_parser():
    parser = argparse.ArgumentParser(
        prog="main.py",
        description="把 Simulink 模型（经典 .mdl 文本格式）或指定子系统编译成自包含的 Lua 模块。",
    )
    parser.add_argument("model", help="输入模型文件路径（.mdl）")
    parser.add_argument("-s", "--subsystem", default=None,
                        help="只编译该子系统，如 Controller 或 Plant/Controller")
    parser.add_argument("-o", "--output", default=None,
                        help="输出 .lua 文件路径（默认与模型同目录同名）")
    parser.add_argument("--dt", type=float, default=0.01,
                        help="写入模块的默认采样步长，单位秒（默认 0.01）")
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    model_path = Path(args.model)
    if not model_path.is_file():
        print("错误：找不到模型文件 %s" % model_path, file=sys.stderr)
        return 1
    try:
        text = model_path.read_text(encoding="utf-8")
        lua_source = compile_model(text, subsystem=args.subsystem, dt=args.dt)
    except CompileError as exc:
        print("编译失败：%s" % exc, file=sys.stderr)
        return 1
    except OSError as exc:
        print("错误：读取模型文件失败：%s" % exc, file=sys.stderr)
        return 1

    output_path = Path(args.output) if args.output else model_path.with_suffix(".lua")
    try:
        with open(output_path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(lua_source)
    except OSError as exc:
        print("错误：写入输出文件失败：%s" % exc, file=sys.stderr)
        return 1

    scope = (" [子系统 %s]" % args.subsystem) if args.subsystem else ""
    shown_out = args.output if args.output else str(model_path.with_suffix(".lua")).replace("\\", "/")
    print("编译成功：%s%s -> %s（%d 行 Lua）"
          % (args.model, scope, shown_out, lua_source.count("\n")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
