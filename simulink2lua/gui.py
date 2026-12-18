"""Tkinter 图形界面（python -m simulink2lua.gui 或 python -m simulink2lua --gui）。

界面只是 gui_core.run_request 的一层薄壳：填模型路径/子系统/步长/参数/输出，
点“编译并生成 Lua”，在下方预览源码并把文件写到输出路径。
"""
from __future__ import annotations

import os
import sys

try:
    import tkinter as tk
    import tkinter.font as tkfont
    from tkinter import filedialog, messagebox, ttk
except ImportError:  # pragma: no cover - 取决于 Python 构建是否带 Tcl/Tk
    tk = None

from .codegen import VERSION
from .errors import SimulinkLuaError
from .gui_core import run_request

APP_TITLE = "Simulink → Lua 编译器"
_MISSING_TK = (
    "当前 Python 解释器缺少 tkinter，无法启动图形界面。\n"
    "请换用自带 Tk 的 Python（python.org 官方安装包默认包含），"
    "或使用命令行版本：python -m simulink2lua <model>。"
)


class App:
    """主窗口。"""

    def __init__(self, root, model=None):
        self.root = root
        self._auto_output = ""  # 上次自动填入的输出路径，切换模型时据此决定是否跟随更新
        self.ui_family = self._pick_ui_font()
        self.mono_family = self._pick_mono_font()

        root.title(APP_TITLE)
        root.geometry("1040x760")
        root.minsize(880, 560)
        self.bg = root.cget("background")
        self._setup_fonts()

        self.var_model = tk.StringVar()
        self.var_subsys = tk.StringVar()
        self.var_dt = tk.StringVar(value="0.01")
        self.var_defines = tk.StringVar()
        self.var_output = tk.StringVar()
        self.var_style = tk.StringVar(value="flat")   # flat = 平铺函数，module = 旧模块风格
        self.var_funcname = tk.StringVar()            # 平铺函数名，空则取子系统名

        self._build_widgets()
        root.bind("<Control-Return>", lambda _e: self._run("compile"))
        root.bind("<F5>", lambda _e: self._run("compile"))
        root.bind("<Configure>", self._on_resize)

        if model:
            self.var_model.set(os.path.abspath(model))
            self._sync_output()
            self._set_status("已载入 %s，点击“编译并生成 Lua”" % os.path.basename(model))

    # ------------------------------------------------------------------ 字体
    def _pick_ui_font(self) -> str:
        families = set(tkfont.families(self.root))
        for name in ("Microsoft YaHei UI", "Microsoft YaHei", "PingFang SC", "Noto Sans CJK SC"):
            if name in families:
                return name
        return "TkDefaultFont"

    def _pick_mono_font(self) -> str:
        families = set(tkfont.families(self.root))
        for name in ("Cascadia Mono", "Consolas", "DejaVu Sans Mono", "Courier New"):
            if name in families:
                return name
        return "TkFixedFont"

    def _setup_fonts(self):
        if self.ui_family != "TkDefaultFont":
            for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
                try:
                    tkfont.nametofont(name).configure(family=self.ui_family, size=10)
                except tk.TclError:
                    pass
        style = ttk.Style(self.root)
        if "vista" in style.theme_names():
            style.theme_use("vista")
        style.configure("Accent.TButton", font=(self.ui_family, 10, "bold"))

    # ------------------------------------------------------------------ 布局
    def _build_widgets(self):
        pad = {"padx": 5, "pady": 4}

        # 底部状态栏先 pack，保证窗口缩小时不被挤掉
        bar = ttk.Frame(self.root, padding=(14, 2, 14, 8))
        bar.pack(side="bottom", fill="x")
        self.status = tk.Label(bar, text="就绪", anchor="w", bg=self.bg,
                               fg="#4b5563", font=(self.ui_family, 10))
        self.status.pack(side="left", fill="x", expand=True)
        tk.Label(bar, text="simulink2lua " + VERSION, anchor="e", bg=self.bg,
                 fg="#8a8f98", font=(self.ui_family, 9)).pack(side="right")

        outer = ttk.Frame(self.root, padding=(14, 12, 14, 4))
        outer.pack(fill="both", expand=True)

        # ---- 表单 ----
        form = ttk.Frame(outer)
        form.pack(fill="x")
        form.columnconfigure(1, weight=1)

        ttk.Label(form, text="模型文件").grid(row=0, column=0, sticky="w", **pad)
        self.entry_model = ttk.Entry(form, textvariable=self.var_model)
        self.entry_model.grid(row=0, column=1, sticky="ew", **pad)
        ttk.Button(form, text="浏览…", width=9, command=self._browse_model).grid(
            row=0, column=2, sticky="e", **pad)

        row1 = ttk.Frame(form)
        row1.grid(row=1, column=0, columnspan=3, sticky="ew")
        row1.columnconfigure(1, weight=1)
        ttk.Label(row1, text="子系统（可选）").grid(row=0, column=0, sticky="w", **pad)
        ttk.Entry(row1, textvariable=self.var_subsys).grid(row=0, column=1, sticky="ew", **pad)
        ttk.Label(row1, text="默认 dt（仅模块风格）").grid(row=0, column=2, sticky="w", **pad)
        ttk.Entry(row1, textvariable=self.var_dt, width=10).grid(row=0, column=3, sticky="w", **pad)

        ttk.Label(form, text="参数定义（可选）").grid(row=2, column=0, sticky="w", **pad)
        self.entry_defines = ttk.Entry(form, textvariable=self.var_defines)
        self.entry_defines.grid(row=2, column=1, sticky="ew", **pad)
        ttk.Label(form, text="Kp=2.5, Ki=0.1", foreground="#7a8088").grid(
            row=2, column=2, sticky="w", **pad)

        ttk.Label(form, text="输出风格").grid(row=3, column=0, sticky="w", **pad)
        style_row = ttk.Frame(form)
        style_row.grid(row=3, column=1, columnspan=2, sticky="ew")
        self.combo_style = ttk.Combobox(
            style_row, textvariable=self.var_style, state="readonly", width=32,
            values=["平铺函数 (func t,p1..pN,g1..gM)", "模块 (f(u,t,g) / M.new)"])
        self.combo_style.current(0)
        self.combo_style.pack(side="left", **pad)
        ttk.Label(style_row, text="函数名", foreground="#7a8088").pack(side="left", padx=(10, 2))
        self.entry_funcname = ttk.Entry(style_row, textvariable=self.var_funcname, width=22)
        self.entry_funcname.pack(side="left", padx=(2, 4))
        ttk.Label(style_row, text="留空取子系统名", foreground="#7a8088").pack(side="left")

        ttk.Label(form, text="输出文件").grid(row=4, column=0, sticky="w", **pad)
        self.entry_output = ttk.Entry(form, textvariable=self.var_output)
        self.entry_output.grid(row=4, column=1, sticky="ew", **pad)
        ttk.Button(form, text="另存为…", width=9, command=self._browse_output).grid(
            row=4, column=2, sticky="e", **pad)

        # ---- 操作按钮 ----
        actions = ttk.Frame(outer)
        actions.pack(fill="x", pady=(10, 2))
        self.btn_compile = ttk.Button(actions, text="编译并生成 Lua", style="Accent.TButton",
                                      command=lambda: self._run("compile"))
        self.btn_compile.pack(side="left")
        ttk.Button(actions, text="仅检查", command=lambda: self._run("check")).pack(
            side="left", padx=(8, 0))
        ttk.Button(actions, text="查看网表", command=lambda: self._run("netlist")).pack(
            side="left", padx=(8, 0))
        ttk.Button(actions, text="复制代码", command=self._copy_preview).pack(side="right")
        ttk.Label(actions, text="Ctrl+Enter / F5 编译", foreground="#8a8f98").pack(
            side="right", padx=(0, 10))

        # ---- 预览区 ----
        box = ttk.LabelFrame(outer, text="输出 / 预览", padding=(8, 6))
        box.pack(fill="both", expand=True, pady=(8, 2))
        box.rowconfigure(0, weight=1)
        box.columnconfigure(0, weight=1)
        self.text = tk.Text(box, wrap="none", font=(self.mono_family, 10),
                            bg="#ffffff", fg="#1f2328", relief="flat",
                            highlightthickness=1, highlightbackground="#d0d5dd",
                            highlightcolor="#4c8bf5", padx=8, pady=6,
                            state="disabled", undo=False)
        ys = ttk.Scrollbar(box, orient="vertical", command=self.text.yview)
        xs = ttk.Scrollbar(box, orient="horizontal", command=self.text.xview)
        self.text.configure(yscrollcommand=ys.set, xscrollcommand=xs.set)
        self.text.grid(row=0, column=0, sticky="nsew")
        ys.grid(row=0, column=1, sticky="ns")
        xs.grid(row=1, column=0, sticky="ew")

        self.entry_model.focus_set()

    def _on_resize(self, event):
        # 状态栏文字过长时自动换行，避免被右侧版本号截断
        if event.widget is self.root:
            self.status.configure(wraplength=max(200, event.width - 190))

    # ------------------------------------------------------------------ 文件选择
    def _browse_model(self):
        path = filedialog.askopenfilename(
            parent=self.root, title="选择 Simulink 模型",
            filetypes=[("Simulink 模型", "*.mdl *.slx"), ("所有文件", "*.*")])
        if not path:
            return
        self.var_model.set(path)
        self._sync_output()
        self._set_status("已选择 %s" % os.path.basename(path))

    def _sync_output(self):
        model = self.var_model.get().strip()
        cur = self.var_output.get().strip()
        if model and (not cur or cur == self._auto_output):
            new = os.path.splitext(model)[0] + ".lua"
            self.var_output.set(new)
            self._auto_output = new

    def _browse_output(self):
        cur = self.var_output.get().strip()
        path = filedialog.asksaveasfilename(
            parent=self.root, title="选择输出 Lua 文件",
            defaultextension=".lua",
            initialfile=os.path.basename(cur) if cur else "model.lua",
            initialdir=os.path.dirname(cur) if cur else None,
            filetypes=[("Lua 文件", "*.lua"), ("所有文件", "*.*")])
        if path:
            self.var_output.set(path)
            self._auto_output = ""

    # ------------------------------------------------------------------ 动作
    def _set_preview(self, content):
        self.text.configure(state="normal")
        self.text.delete("1.0", "end")
        if content:
            self.text.insert("1.0", content)
        self.text.configure(state="disabled")
        self.text.yview_moveto(0.0)
        self.text.xview_moveto(0.0)

    def _set_status(self, text, kind="info"):
        colors = {"info": "#4b5563", "ok": "#1a7f37", "err": "#b3261e"}
        self.status.configure(text=text, fg=colors.get(kind, "#4b5563"))

    def _copy_preview(self):
        content = self.text.get("1.0", "end-1c")
        if not content:
            return
        self.root.clipboard_clear()
        self.root.clipboard_append(content)
        self._set_status("已复制 %d 个字符到剪贴板" % len(content))

    def _run(self, mode):
        dt_text = self.var_dt.get().strip()
        try:
            dt = float(dt_text)
        except ValueError:
            self._set_status("步长 dt 必须是数字，当前为 %r" % dt_text, "err")
            messagebox.showerror("参数错误", "步长 dt 必须是数字，当前为 %r" % dt_text,
                                 parent=self.root)
            return
        style = "flat" if self.var_style.get().startswith("平铺") else "module"
        self.root.configure(cursor="watch")
        self.root.update_idletasks()
        try:
            result = run_request(self.var_model.get(), subsystem=self.var_subsys.get(),
                                 dt=dt, defines=self.var_defines.get(),
                                 output=self.var_output.get(), mode=mode,
                                 style=style, func_name=self.var_funcname.get())
        except (SimulinkLuaError, ValueError, OSError) as exc:
            self.root.configure(cursor="")
            text = str(exc)
            self._set_status("失败：%s" % text.splitlines()[0], "err")
            title = "无法读取模型" if mode == "netlist" else "编译失败"
            messagebox.showerror(title, text, parent=self.root)
            return
        except Exception as exc:  # 兜底，避免 GUI 线程里静默崩溃
            self.root.configure(cursor="")
            self._set_status("内部错误：%s" % exc, "err")
            messagebox.showerror("内部错误", "%s: %s" % (type(exc).__name__, exc), parent=self.root)
            return
        self.root.configure(cursor="")

        if mode == "netlist":
            self._set_preview(result.netlist)
            self._set_status("网表  ·  " + result.summary, "info")
        else:
            self._set_preview(result.lua)
            prefix = "编译成功" if mode == "compile" else "检查通过"
            tail = "（%d 条警告）" % len(result.warnings) if result.warnings else ""
            self._set_status("%s：%s%s" % (prefix, result.summary, tail), "ok")
        if result.warnings:
            messagebox.showwarning("警告", "编译已完成，但存在以下警告：\n\n" + "\n".join(result.warnings),
                                   parent=self.root)


def _enable_dpi_awareness():
    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass


def main(model=None) -> int:
    if tk is None:
        sys.stderr.write(_MISSING_TK + "\n")
        return 1
    if model is None and len(sys.argv) > 1:
        model = sys.argv[1]
    _enable_dpi_awareness()
    root = tk.Tk()
    App(root, model=model)
    root.mainloop()
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
