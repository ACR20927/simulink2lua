"""Lua code generation from a flattened Simulink netlist."""
from __future__ import annotations

import heapq
import os
import re
from typing import Dict, List, Optional, Tuple

from . import blocks as B
from .blocks import Ctx, SPECS, direct_feedthrough
from .errors import AlgebraicLoopError, ParamError, SimulinkLuaError, UnsupportedBlockError
from .model import System, block_ports, find_scope_system, load_model
from .netlist import Driver, FlatBlock, FlatNetlist, flatten

__all__ = ["LuaGenerator", "compile_model", "load_runtime", "VERSION"]

VERSION = "1.0.0"
DEFAULT_DT = 0.01

_RUNTIME_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runtime.lua")


def load_runtime() -> str:
    with open(_RUNTIME_PATH, "r", encoding="utf-8") as fh:
        return fh.read()


def _strip_runtime_block(runtime: str, tag: str) -> str:
    start = runtime.index("-- [%s]" % tag)
    if start > 0 and runtime[start - 1] == "\n":
        start -= 1  # also drop the blank separator line above the block
    end = runtime.index("-- [/%s]\n" % tag) + len("-- [/%s]\n" % tag)
    return runtime[:start] + runtime[end:]


def _runtime_for(n_guarded: int, n_while: int = 0) -> str:
    """Return the runtime text; drop helpers the model does not use."""
    runtime = load_runtime()
    if not n_guarded:
        runtime = _strip_runtime_block(runtime, "rt.enabled")
    if not n_while:
        runtime = _strip_runtime_block(runtime, "rt.cond")
    return runtime


def _comment(text: str) -> str:
    """Make a string safe to place inside a single-line Lua comment."""
    return str(text).replace("\r", " ").replace("\n", " ")


_LUA_KEYWORDS = {
    "and", "break", "do", "else", "elseif", "end", "false", "for", "function",
    "if", "in", "local", "nil", "not", "or", "repeat", "return", "then", "true",
    "until", "while", "goto",
}


def _lua_ident(name: str, fallback: str) -> str:
    """Turn a Simulink block name into a valid, unique-ish Lua identifier."""
    s = re.sub(r"[^A-Za-z0-9_]", "_", str(name or "")).strip("_")
    if not s:
        s = fallback
    if s[0].isdigit():
        s = "_" + s
    if s in _LUA_KEYWORDS:
        s = "_" + s
    return s


class LuaGenerator:
    def __init__(self, flat: FlatNetlist, env: Optional[Dict] = None,
                 dt: float = DEFAULT_DT, source_label: str = ""):
        self.flat = flat
        self.env = dict(env or {})
        self.dt = float(dt)
        self.source_label = source_label or flat.source or "<memory>"
        self._by_id: Dict[int, FlatBlock] = {fb.id: fb for fb in flat.blocks}
        self.order: List[int] = []
        self.contexts: Dict[int, Ctx] = {}
        self.store_modes: Dict[Tuple, str] = {}
        self.store_extra_deps: Dict[int, set] = {}
        self.external_globals: List[str] = []

    # -- helpers -------------------------------------------------------------
    def driver_expr(self, drv: Driver) -> str:
        if drv is None:
            return "rt.ZERO"
        if drv[0] == "in":
            return "in%d" % (drv[1] + 1)
        return "v[%d][%d]" % (drv[1], drv[2] + 1)

    def _name_of(self, bid: int) -> str:
        fb = self._by_id.get(bid)
        return fb.path if fb else "block#%d" % bid

    # -- Enabled Subsystem guards ---------------------------------------------
    def guard_expr(self, guards) -> str:
        """Lua boolean expression that is true while all Enable signals are > 0."""
        return " and ".join("rt.enabled(%s)" % self.driver_expr(d) for d in guards)

    INTERNAL_TYPES = ("GatedHold", "WhileIterCount")

    def count_blocks(self) -> int:
        """Number of model blocks (internal helper blocks are not counted)."""
        return sum(1 for bid in self.order
                   if self._by_id[bid].block.block_type not in self.INTERNAL_TYPES)

    # -- validation ----------------------------------------------------------
    def check_supported(self):
        bad = []
        for fb in self.flat.blocks:
            bt = fb.block.block_type
            if bt in SPECS:
                continue
            reason = "unsupported block type %r" % bt
            if bt in ("SubSystem", "Subsystem"):
                reason = ("subsystem block without an internal block diagram "
                          "(MATLAB Function / Stateflow / model reference blocks are not supported)")
            bad.append((fb.path, bt, reason))
        if bad:
            raise UnsupportedBlockError(bad)

    # -- data stores ----------------------------------------------------------
    def _analyze_stores(self):
        """Decide write-first vs read-first ordering for every data store.

        Default Simulink order: a Data Store Write executes before same-step
        Data Store Reads (write-first), so reads see the value written in this
        step.  For feedback loops through data stores Simulink still runs the
        model (there is no algebraic-loop error): within a cyclic group of
        stores the first store keeps write-first order while the remaining
        stores read the value from the previous step (their writes are
        committed in the state-update pass).  Verified against MATLAB R2024b:

        * single-store read-modify-write (read A -> ... -> write A): read A
          sees the old value;
        * two/three-store cycle (read A -> write B, read B -> write A, ...):
          the first store stays write-first, the other stores read old values.

        The store dependency graph has an edge S -> T when a Data Store Read
        of S can reach (through signal / guard dependencies) a Data Store
        Write of T.  A self-loop is a read-modify-write store; an SCC with
        several stores is a cross-store feedback loop.
        """
        flat = self.flat
        writers: Dict[Tuple, List[int]] = {}
        readers: Dict[Tuple, List[int]] = {}
        for fb in flat.blocks:
            if fb.store is None:
                continue
            if fb.block.block_type == "DataStoreWrite":
                writers.setdefault(fb.store, []).append(fb.id)
            elif fb.block.block_type == "DataStoreRead":
                readers.setdefault(fb.store, []).append(fb.id)

        # signal / guard dependencies between blocks (static graph)
        signal_succ: Dict[int, set] = {}
        for fb in flat.blocks:
            for drv in self._block_dep_drivers(fb):
                if drv is not None and drv[0] == "blk":
                    signal_succ.setdefault(drv[1], set()).add(fb.id)

        def reachable(starts):
            seen = set()
            stack = list(starts)
            while stack:
                u = stack.pop()
                for v in signal_succ.get(u, ()):
                    if v not in seen:
                        seen.add(v)
                        stack.append(v)
            return seen

        keys = sorted(set(writers) | set(readers),
                      key=lambda k: (k[0], str(k[1])))
        modes: Dict[Tuple, str] = {key: "write_first" for key in keys}

        # store reachability through signal paths: reach[S] = stores whose
        # writer is downstream of a reader of S
        reach: Dict[Tuple, set] = {}
        for key in keys:
            rs = readers.get(key, [])
            hit = set()
            if rs:
                r = reachable(rs)
                for other in keys:
                    if any(w in r for w in writers.get(other, [])):
                        hit.add(other)
            reach[key] = hit

        def sccs(active, graph):
            """Tarjan SCCs on sorted active store keys."""
            index_of: Dict[Tuple, int] = {}
            low: Dict[Tuple, int] = {}
            onstack: Dict[Tuple, bool] = {}
            stack: List[Tuple] = []
            out: List[List[Tuple]] = []
            counter = [0]

            def visit(v):
                index_of[v] = low[v] = counter[0]
                counter[0] += 1
                stack.append(v)
                onstack[v] = True
                for w in sorted(graph[v] & set(active)):
                    if w not in index_of:
                        visit(w)
                        low[v] = min(low[v], low[w])
                    elif onstack.get(w):
                        low[v] = min(low[v], index_of[w])
                if low[v] == index_of[v]:
                    comp = []
                    while True:
                        w = stack.pop()
                        onstack[w] = False
                        comp.append(w)
                        if w == v:
                            break
                    out.append(sorted(comp))
            for v in active:
                if v not in index_of:
                    visit(v)
            return out

        while True:
            active = [k for k in keys
                      if modes[k] == "write_first" and readers.get(k) and writers.get(k)]
            if not active:
                break
            changed = False
            for comp in sccs(active, reach):
                cyclic = len(comp) > 1 or comp[0] in reach.get(comp[0], ())
                if not cyclic:
                    continue
                if len(comp) == 1:
                    # read-modify-write loop: the store reads the old value
                    modes[comp[0]] = "read_first"
                    changed = True
                else:
                    # cross-store loop: keep the first store write-first,
                    # the others fall back to reading the previous value
                    for k in comp[1:]:
                        modes[k] = "read_first"
                    changed = True
            if not changed:
                break

        extra: Dict[int, set] = {}
        for key in keys:
            if modes[key] == "write_first":
                for r in readers.get(key, []):
                    extra.setdefault(r, set()).update(writers.get(key, []))
        self.store_modes = modes
        self.store_extra_deps = extra
        self.external_globals = sorted({
            fb.store[1] for fb in flat.blocks
            if fb.store is not None and fb.store[0] == "global"})

    # -- scheduling ----------------------------------------------------------
    def topo_sort(self) -> List[int]:
        ids = [fb.id for fb in self.flat.blocks]
        n = len(ids)
        index = {bid: k for k, bid in enumerate(ids)}
        deps: List[List[int]] = [[] for _ in range(n)]
        for fb in self.flat.blocks:
            sources = list(fb.guards)  # Enable signals must be evaluated first
            if direct_feedthrough(fb.block, self.env):
                sources = list(fb.inputs) + sources
            seen = set()
            for drv in sources:
                if drv is not None and drv[0] == "blk":
                    src = drv[1]
                    if src in index and src not in seen:
                        seen.add(src)
                        deps[index[fb.id]].append(src)
            for extra in self.store_extra_deps.get(fb.id, ()):
                if extra in index and extra not in seen:
                    seen.add(extra)
                    deps[index[fb.id]].append(extra)

        state = [0] * n  # 0 = unseen, 1 = on stack, 2 = done
        order: List[int] = []
        for start in range(n):
            if state[start] != 0:
                continue
            stack = [(start, 0)]
            while stack:
                node, i = stack[-1]
                if i == 0:
                    state[node] = 1
                if i < len(deps[node]):
                    stack[-1] = (node, i + 1)
                    nxt_id = deps[node][i]
                    nxt = index[nxt_id]
                    st = state[nxt]
                    if st == 1:
                        pos = next(k for k, (u, _) in enumerate(stack) if u == nxt)
                        chain = [self._name_of(ids[u]) for (u, _) in stack[pos:]]
                        chain.append(self._name_of(ids[nxt]))
                        raise AlgebraicLoopError(chain)
                    if st == 0:
                        stack.append((nxt, 0))
                else:
                    state[node] = 2
                    order.append(ids[node])
                    stack.pop()
        self.order = order
        return order

    # -- scheduling across While Iterator regions -----------------------------
    def _block_dep_drivers(self, fb: FlatBlock):
        """Drivers that must be evaluated before ``fb`` may run."""
        sources = list(fb.guards)
        if direct_feedthrough(fb.block, self.env):
            sources = list(fb.inputs) + sources
        return sources

    def _schedule_units(self) -> List[int]:
        """Order top-level units (plain blocks and whole While regions)."""
        flat = self.flat
        by_id = self._by_id
        unit_blocks: Dict[Tuple, List[int]] = {}
        for fb in flat.blocks:
            if fb.loop_id is None:
                unit_blocks[("b", fb.id)] = [fb.id]
        for rid in flat.while_regions:
            unit_blocks[("w", rid)] = []
        for fb in flat.blocks:
            if fb.loop_id is not None:
                unit_blocks.setdefault(("w", fb.loop_id), []).append(fb.id)
        for key in unit_blocks:
            unit_blocks[key].sort()
        units = sorted(unit_blocks)

        deps: Dict[Tuple, set] = {u: set() for u in units}
        for u in units:
            drivers = []
            extra_ids = []
            if u[0] == "b":
                drivers = self._block_dep_drivers(by_id[u[1]])
                extra_ids = list(self.store_extra_deps.get(u[1], ()))
            else:
                region = flat.while_regions[u[1]]
                for bid in unit_blocks[u]:
                    drivers.extend(self._block_dep_drivers(by_id[bid]))
                    extra_ids.extend(self.store_extra_deps.get(bid, ()))
                drivers.extend([region.cond, region.ic])
            src_ids = [drv[1] for drv in drivers if drv is not None and drv[0] == "blk"]
            src_ids.extend(extra_ids)
            for src in src_ids:
                src_fb = by_id.get(src)
                if src_fb is None:
                    continue
                su = ("w", src_fb.loop_id) if src_fb.loop_id is not None else ("b", src)
                if su != u:
                    deps[u].add(su)

        children: Dict[Tuple, List[Tuple]] = {u: [] for u in units}
        indeg = {u: 0 for u in units}
        for u in units:
            for d in deps[u]:
                children[d].append(u)
                indeg[u] += 1
        ready = [u for u in units if indeg[u] == 0]
        heapq.heapify(ready)
        unit_order: List[Tuple] = []
        while ready:
            u = heapq.heappop(ready)
            unit_order.append(u)
            for ch in children[u]:
                indeg[ch] -= 1
                if indeg[ch] == 0:
                    heapq.heappush(ready, ch)
        if len(unit_order) != len(units):
            remaining = [u for u in units if indeg[u] > 0]
            raise AlgebraicLoopError(self._unit_cycle(remaining, deps, unit_blocks))

        self.unit_order = unit_order
        self.region_body_orders: Dict[int, List[int]] = {}
        order: List[int] = []
        for u in unit_order:
            if u[0] == "b":
                order.append(u[1])
            else:
                rid = u[1]
                body = self._region_body_order(rid, unit_blocks[u])
                self.region_body_orders[rid] = body
                order.extend(body)
        self.order = order
        return order

    def _unit_label(self, u: Tuple, unit_blocks) -> str:
        if u[0] == "b":
            return self._name_of(u[1])
        return "%s (While Iterator Subsystem)" % self.flat.while_regions[u[1]].path

    def _unit_cycle(self, remaining, deps, unit_blocks) -> List[str]:
        rem = set(remaining)
        for start in sorted(rem):
            path: List[Tuple] = []
            pos: Dict[Tuple, int] = {}
            u = start
            while u is not None and u not in pos:
                pos[u] = len(path)
                path.append(u)
                cand = sorted(d for d in deps[u] if d in rem)
                u = cand[0] if cand else None
            if u is not None and u in pos:
                cycle = path[pos[u]:] + [u]
                return [self._unit_label(x, unit_blocks) for x in cycle]
        return [self._unit_label(sorted(rem)[0], unit_blocks)]

    def _region_body_order(self, rid: int, body_ids: List[int]) -> List[int]:
        """Topologically order the blocks executed inside While region ``rid``."""
        ids = list(body_ids)
        index = {bid: k for k, bid in enumerate(ids)}
        n = len(ids)
        deps: List[List[int]] = [[] for _ in range(n)]
        for fb in (self._by_id[bid] for bid in ids):
            seen = set()
            for drv in self._block_dep_drivers(fb):
                if drv is not None and drv[0] == "blk":
                    src = drv[1]
                    if src in index and src not in seen:
                        seen.add(src)
                        deps[index[fb.id]].append(src)
            for extra in self.store_extra_deps.get(fb.id, ()):
                if extra in index and extra not in seen:
                    seen.add(extra)
                    deps[index[fb.id]].append(extra)
        state = [0] * n
        order: List[int] = []
        for start in range(n):
            if state[start] != 0:
                continue
            stack = [(start, 0)]
            while stack:
                node, i = stack[-1]
                if i == 0:
                    state[node] = 1
                if i < len(deps[node]):
                    stack[-1] = (node, i + 1)
                    nxt = index[deps[node][i]]
                    st = state[nxt]
                    if st == 1:
                        pos = next(k for k, (u, _) in enumerate(stack) if u == nxt)
                        chain = [self._name_of(ids[u]) for (u, _) in stack[pos:]]
                        chain.append(self._name_of(ids[nxt]))
                        raise AlgebraicLoopError(chain)
                    if st == 0:
                        stack.append((nxt, 0))
                else:
                    state[node] = 2
                    order.append(ids[node])
                    stack.pop()
        return order

    # -- block translation ---------------------------------------------------
    def _translate(self, fb: FlatBlock) -> Ctx:
        ctx = Ctx(fb, self)
        fn = SPECS[fb.block.block_type]
        try:
            fn(ctx)
        except SimulinkLuaError:
            raise
        except ParamError:
            raise
        except IndexError:
            raise ParamError("%s (%s): block has fewer input ports than expected"
                             % (fb.path, fb.block.block_type))
        except Exception as exc:  # pragma: no cover - defensive
            raise ParamError("%s (%s): failed to translate block: %s: %s"
                             % (fb.path, fb.block.block_type, type(exc).__name__, exc))
        if ctx.outputs is None or len(ctx.outputs) == 0:
            raise ParamError("%s (%s): block translation produced no output expression"
                             % (fb.path, fb.block.block_type))
        return ctx

    # -- emission helpers ------------------------------------------------------
    def _emit_block_output(self, w, ctx: Ctx, base: str):
        bid = ctx.id
        fb = ctx.fb
        guard = self.guard_expr(fb.guards) if fb.guards else ""
        tag = "  [enabled]" if guard else ""
        w(base + "-- [%d] %s (%s)%s" % (bid, _comment(fb.path), _comment(fb.block.block_type), tag))
        w(base + "do")
        if guard:
            w(base + "  if %s then" % guard)
            pad = base + "    "
        else:
            pad = base + "  "
        if ctx.has_state:
            w(pad + "local S = s[%d]" % bid)
        for ln in ctx.lines:
            w(pad + ln)
        w(pad + "v[%d] = { %s }" % (bid, ", ".join(ctx.outputs)))
        if guard:
            w(pad + "held[%d] = v[%d]" % (bid, bid))
            w(base + "  else")
            zeros = ", ".join(["rt.ZERO"] * len(ctx.outputs))
            w(base + "    v[%d] = held[%d] or { %s }" % (bid, bid, zeros))
            w(base + "  end")
        w(base + "end")

    def _emit_block_update(self, w, ctx: Ctx, base: str):
        bid = ctx.id
        fb = ctx.fb
        guard = self.guard_expr(fb.guards) if fb.guards else ""
        tag = "  [enabled]" if guard else ""
        w(base + "-- [%d] %s (%s) update%s" % (bid, _comment(fb.path), _comment(fb.block.block_type), tag))
        if guard:
            w(base + "if %s then" % guard)
            w(base + "  do")
            pad = base + "    "
        else:
            w(base + "do")
            pad = base + "  "
        if ctx.has_state:
            w(pad + "local S = s[%d]" % bid)
        for ln in ctx.update_lines:
            w(pad + ln)
        if guard:
            w(base + "  end")
            w(base + "end")
        else:
            w(base + "end")

    def _emit_while(self, w, code: Dict[int, Ctx], rid: int):
        region = self.flat.while_regions[rid]
        body = self.region_body_orders[rid]
        base = "  "
        w(base + "-- ===== [%d] %s (While Iterator Subsystem, %s, MaxIters=%s%s) =====" % (
            rid, _comment(region.path), region.loop_type, region.max_iters,
            ", reset states" if region.reset_states else ""))
        w(base + "do")
        inner = base + "  "
        # Outputs of the body hold their previous value when the loop is skipped
        # (IC <= 0); on the very first step they start at zero.
        for bid in body:
            ctx = code[bid]
            zeros = ", ".join(["rt.ZERO"] * len(ctx.outputs))
            w(inner + "if v[%d] == nil then v[%d] = { %s } end" % (bid, bid, zeros))
        if region.count_id is not None:
            w(inner + "v[%d] = { rt.ZERO }" % region.count_id)
        if region.reset_states:
            for bid in body:
                ctx = code[bid]
                if ctx.init_lines:
                    w(inner + "-- reset states of [%d] %s" % (bid, _comment(ctx.fb.path)))
                    for ln in ctx.init_lines:
                        w(inner + ln)
        if region.loop_type == "while":
            w(inner + "if rt.cond(%s) then" % self.driver_expr(region.ic))
            loop_base = inner + "  "
        else:
            loop_base = inner
        w(loop_base + "local witer_%d = 0" % rid)
        w(loop_base + "while true do")
        body_base = loop_base + "  "
        w(body_base + "witer_%d = witer_%d + 1" % (rid, rid))
        for bid in body:
            self._emit_block_output(w, code[bid], body_base)
        w(body_base + "local wcond_%d = rt.cond(%s)" % (rid, self.driver_expr(region.cond)))
        for bid in body:
            ctx = code[bid]
            if ctx.update_lines:
                self._emit_block_update(w, ctx, body_base)
        if region.max_iters > 0:
            w(body_base + "if witer_%d >= %d or not wcond_%d then break end" % (
                rid, region.max_iters, rid))
        else:
            w(body_base + "if not wcond_%d then break end" % rid)
        w(loop_base + "end")
        if region.loop_type == "while":
            w(inner + "end")
        w(base + "end")

    # -- generation ----------------------------------------------------------
    def _prepare(self):
        """Validate, analyze stores, schedule and translate.  Returns the
        shared data both code-generation styles need."""
        self.check_supported()
        self._analyze_stores()
        flat = self.flat
        ext = list(self.external_globals)
        if flat.while_regions:
            order = self._schedule_units()
        else:
            order = self.topo_sort()
            self.unit_order = None
        code: Dict[int, Ctx] = {}
        for bid in order:
            code[bid] = self._translate(self._by_id[bid])
        self.contexts = code

        n_inputs = flat.n_inputs
        n_outputs = len(flat.outputs)
        n_stateful = sum(1 for b in order if code[b].init_lines)
        n_blocks = self.count_blocks()
        n_guarded = sum(1 for b in order if self._by_id[b].guards)
        n_while = len(flat.while_regions)
        has_while = bool(flat.while_regions)
        return (flat, ext, order, code, n_inputs, n_outputs, n_stateful,
                n_blocks, n_guarded, n_while, has_while)

    def generate(self) -> str:
        (flat, ext, order, code, n_inputs, n_outputs, n_stateful,
         n_blocks, n_guarded, n_while, has_while) = self._prepare()
        out: List[str] = []
        w = out.append

        # ---- header --------------------------------------------------------
        w("--[[")
        w("  simulink2lua v%s -- generated Lua model (do not edit by hand)" % VERSION)
        w("  source       : %s" % _comment(self.source_label))
        w("  scope        : %s" % _comment(flat.scope_path or "<root model>"))
        w("  blocks       : %d   stateful blocks: %d" % (n_blocks, n_stateful))
        w("  inputs       : %d   outputs: %d" % (n_inputs, n_outputs))
        if n_guarded:
            w("  enabled      : %d blocks inside Enabled Subsystems" % n_guarded)
            w("                 (outputs and states are held while Enable <= 0)")
        if n_while:
            w("  iterators    : %d While Iterator Subsystem(s)" % n_while)
        if ext:
            w("  globals      : %s   (external data stores)" % ", ".join(ext))
        w("  default dt   : %s s  (forward Euler for continuous blocks)" % self.dt)
        w("")
        w("  Usage (functional - no new / reset / dt to set):")
        w("    local f = require('this_file')        -- the module itself is callable")
        w("    for k = 0, 300 do")
        w("      local t = k * 0.01                 -- you drive time in Lua")
        w("      local y = f({ u1, u2 }, t)         -- dt comes from successive t")
        w("    end")
        w("    -- state lives inside f and advances on each call;")
        w("    -- call f.reset() to start over with the initial states.")
        w("  Usage (object API - still available):")
        w("    local M = require('this_file')")
        w("    local mdl = M.new({ dt = 0.01 })      -- dt / t0 are optional")
        if ext:
            w("    local y = mdl:step({ u1, u2 }, t, { %s = 0.0 })" % ext[0])
            w("              -- external global data stores are passed as the 3rd")
            w("              -- argument (a table indexed by store name; optional,")
            w("              -- defaults to M.new({ globals = {...} }) or zeros)")
        w("    local y = mdl:step({ u1, u2 })        -- one sample; t advances by dt")
        w("    local y2 = mdl:step({ u1 }, 0.5)      -- or pass t explicitly")
        w("    mdl:reset()                           -- initial states, t = t0")
        w("  Signals are Lua arrays of numbers (a scalar is a 1-element array).")
        w("  Continuous blocks (Integrator, Transfer Fcn, State-Space, Derivative,")
        w("  PID) use forward Euler with step dt; discrete blocks use exact")
        w("  recursions.  The model is compiled for a single sample rate.")
        w("]]")
        w("")
        w(_runtime_for(n_guarded, n_while).rstrip())
        w("")
        w("local Model = {}")
        w("Model.__index = Model")
        w("")
        w("local DEFAULT_DT = %s" % B.lua_num(self.dt))
        w("")
        w("local function init_state(s)")
        wrote_init = False
        for st in flat.stores:
            wrote_init = True
            w("  -- data store %s" % _comment(st.name))
            w("  s[%d] = { v = %s }" % (st.id, B.lua_arr(st.initial)))
        for bid in order:
            ctx = code[bid]
            if not ctx.init_lines:
                continue
            wrote_init = True
            w("  -- [%d] %s (%s)" % (bid, _comment(ctx.fb.path), _comment(ctx.block.block_type)))
            for ln in ctx.init_lines:
                w("  " + ln)
        if not wrote_init:
            w("  -- (model has no persistent state)")
        w("end")
        w("")
        w("local M = {}")
        w("")
        w("M.tool = \"simulink2lua %s\"" % VERSION)
        w("M.source = %s" % B.lua_str(self.source_label))
        w("M.scope = %s" % B.lua_str(flat.scope_path))
        w("M.n_inputs = %d" % n_inputs)
        w("M.n_outputs = %d" % n_outputs)
        w("M.n_blocks = %d" % n_blocks)
        w("M.n_stateful = %d" % n_stateful)
        w("M.default_dt = DEFAULT_DT")
        if ext:
            w("M.globals = { %s }" % ", ".join(B.lua_str(n) for n in ext))
        w("")
        w("function M.new(params)")
        w("  params = params or {}")
        w("  local self = setmetatable({}, Model)")
        w("  self.dt = params.dt or DEFAULT_DT")
        w("  self.t0 = params.t0 or 0.0")
        if ext:
            w("  self.g = params.globals or {}")
        w("  self:reset()")
        w("  return self")
        w("end")
        w("")
        w("function Model:reset()")
        w("  self.t = self.t0")
        w("  self.state = {}")
        w("  init_state(self.state)")
        if n_guarded:
            w("  self.held = {}")
        if has_while:
            w("  self.v = {}")
        w("  return self")
        w("end")
        w("")
        if ext:
            w("function Model:step(u, t, g)")
        else:
            w("function Model:step(u, t)")
        w("  local s = self.state")
        w("  local dt = self.dt")
        if has_while:
            w("  local v = self.v")
        else:
            w("  local v = {}")
        if n_guarded:
            w("  local held = self.held")
        w("  t = t or self.t")
        w("  u = u or {}")
        if ext:
            w("  g = g or self.g")
        for k in range(1, n_inputs + 1):
            w("  local in%d = rt.sig(u[%d])" % (k, k))
        w("")
        w("  -- ---------------- output pass (topological order) ----------------")
        if has_while:
            for u in self.unit_order:
                if u[0] == "b":
                    self._emit_block_output(w, code[u[1]], "  ")
                else:
                    self._emit_while(w, code, u[1])
        else:
            for bid in order:
                self._emit_block_output(w, code[bid], "  ")
        w("")
        w("  -- ---------------- state update pass ----------------")
        wrote_update = False
        if has_while:
            for u in self.unit_order:
                if u[0] != "b":
                    continue  # state updates of While bodies happen inside the loop
                ctx = code[u[1]]
                if not ctx.update_lines:
                    continue
                wrote_update = True
                self._emit_block_update(w, ctx, "  ")
        else:
            for bid in order:
                ctx = code[bid]
                if not ctx.update_lines:
                    continue
                wrote_update = True
                self._emit_block_update(w, ctx, "  ")
        if not wrote_update:
            w("  -- (no state updates)")
        w("")
        w("  self.t = t + dt")
        outs = [self.driver_expr(d) for d in flat.outputs]
        w("  return { %s }" % ", ".join(outs))
        w("end")
        w("")
        # Functional facade: make the module table itself callable so callers can
        # just do `local f = require('m'); local y = f(u, t)` with no new/step/dt.
        # A single hidden instance holds the state; t drives time, and dt is
        # inferred from the gap between successive t values (default the first).
        w("-- ---------------- functional facade ----------------")
        w("local _fn_model = nil   -- hidden shared instance")
        w("local _fn_last_t = nil  -- previous t, for dt inference")
        w("local _fn_last_u = nil  -- previous u, to infer t when omitted")
        w("")
        w("local function _fn_instance()")
        w("  if _fn_model == nil then _fn_model = M.new({}) end")
        w("  return _fn_model")
        w("end")
        w("")
        w("function M.reset()")
        w("  local m = _fn_instance()")
        w("  m:reset()")
        w("  _fn_last_t = nil")
        w("  _fn_last_u = nil")
        w("  return M")
        w("end")
        w("")
        w("setmetatable(M, {")
        w("  __call = function(_, u, t, g)")
        w("    local m = _fn_instance()")
        w("    if t == nil and u ~= nil then")
        w("      -- no explicit t: advance one model step like the object API")
        w("      t = m.t + m.dt")
        w("    end")
        w("    if t ~= nil and _fn_last_t ~= nil then")
        w("      local h = t - _fn_last_t")
        w("      if h > 0 then m.dt = h end")
        w("    end")
        w("    if t ~= nil then _fn_last_t = t end")
        w("    if u ~= nil then _fn_last_u = u end")
        w("    return m:step(u, t, g)")
        w("  end,")
        w("})")
        w("")
        w("return M")
        w("")
        return "\n".join(out)

    def generate_function(self, func_name: str = "") -> str:
        """Generate a *flat function* style module.

        The compiled model becomes a single plain function

            function NAME(t, p1, ..., pN, g1, ..., gM) ... return y end

        ``t`` is the absolute time supplied by the caller; ``dt`` is derived
        inside the function as ``t - previous_t`` (0 on the first call).
        External globals are positional parameters, not a separate setter
        table.  Only persistent block state (states, holds, signals) lives in
        module-level locals *outside* the function.  This is an alternative to
        :meth:`generate`; block translation is shared.

        ``func_name`` defaults to a sanitised version of the scope path.
        """
        (flat, ext, order, code, n_inputs, n_outputs, n_stateful,
         n_blocks, n_guarded, n_while, has_while) = self._prepare()

        name = _lua_ident(func_name or flat.scope_path or "model", "model")

        # Positional parameters: absolute time, Inports, external globals.
        param_names: List[str] = ["t"]   # t is always the first parameter
        used = {"t", "dt", "s", "held", "v", "g", "_last_t"}
        used.update("in%d" % (k + 1) for k in range(n_inputs))
        raw_names = list(flat.input_names or [])
        for k in range(n_inputs):
            raw = raw_names[k] if k < len(raw_names) else ("u%d" % (k + 1))
            pname = _lua_ident(raw, "u%d" % (k + 1))
            base = pname
            n = 2
            while pname in used:
                pname = "%s_%d" % (base, n)
                n += 1
            used.add(pname)
            param_names.append(pname)
        input_params = list(param_names[1:])

        # External globals become trailing parameters, never a setter table.
        global_params: List[tuple] = []  # (global name, Lua parameter name)
        for gname in ext:
            pname = _lua_ident(gname, "g")
            base = pname
            n = 2
            while pname in used:
                pname = "%s_%d" % (base, n)
                n += 1
            used.add(pname)
            global_params.append((gname, pname))
            param_names.append(pname)

        out: List[str] = []
        w = out.append

        # ---- header --------------------------------------------------------
        w("--[[")
        w("  simulink2lua v%s -- generated Lua model (do not edit by hand)" % VERSION)
        w("  style        : flat function")
        w("  source       : %s" % _comment(self.source_label))
        w("  scope        : %s" % _comment(flat.scope_path or "<root model>"))
        w("  blocks       : %d   stateful blocks: %d" % (n_blocks, n_stateful))
        w("  inputs       : %d   outputs: %d" % (n_inputs, n_outputs))
        if n_guarded:
            w("  enabled      : %d blocks inside Enabled Subsystems" % n_guarded)
        if n_while:
            w("  iterators    : %d While Iterator Subsystem(s)" % n_while)
        if ext:
            w("  globals      : %s   (external data stores)" % ", ".join(ext))
        w("")
        w("  Usage:")
        w("    local M = require('this_file')   -- M.fn is the function below")
        w("    local y = %s(%s)" % (name, ", ".join(param_names)))
        w("    -- t: absolute time; dt is computed as t - previous t (0 on first call)")
        if ext:
            w("    -- trailing %d argument(s) are external globals, in this order: %s"
              % (len(ext), ", ".join(ext)))
        if n_outputs == 1:
            w("    -- returns a scalar (or a vector when the output port is a vector)")
        else:
            w("    -- returns %d values, one per Outport" % n_outputs)
        w("    M.reset()               -- optional: clear persistent states")
        w("  Only block state lives in module-level locals outside the function.")
        w("]]")
        w("")
        w(_runtime_for(n_guarded, n_while).rstrip())
        w("")

        # ---- module-level state (upvalues of the flat function) ------------
        w("local _last_t = nil    -- previous call time; dt comes from the caller's t")
        w("local s = {}            -- block states")
        w("local held = {}         -- held values of disabled blocks")
        w("local v = {}            -- signal values (persist for While regions)")
        w("")
        w("local function init_state(st)")
        wrote_init = False
        for st in flat.stores:
            wrote_init = True
            w("  -- data store %s" % _comment(st.name))
            w("  st[%d] = { v = %s }" % (st.id, B.lua_arr(st.initial)))
        for bid in order:
            ctx = code[bid]
            if not ctx.init_lines:
                continue
            wrote_init = True
            w("  -- [%d] %s (%s)" % (bid, _comment(ctx.fb.path), _comment(ctx.block.block_type)))
            for ln in ctx.init_lines:
                # init_lines refer to the state table as `s[...]`; redirect to `st`
                w("  " + ln.replace("s[", "st["))
        if not wrote_init:
            w("  -- (model has no persistent state)")
        w("end")
        w("init_state(s)")
        w("")

        # ---- metadata / control API ----------------------------------------
        w("local M = {}")
        w("")
        w("M.tool = \"simulink2lua %s\"" % VERSION)
        w("M.source = %s" % B.lua_str(self.source_label))
        w("M.scope = %s" % B.lua_str(flat.scope_path))
        w("M.func_name = %s" % B.lua_str(name))
        w("M.n_inputs = %d" % n_inputs)
        w("M.n_outputs = %d" % n_outputs)
        w("M.n_blocks = %d" % n_blocks)
        w("M.n_stateful = %d" % n_stateful)
        w("M.param_names = { %s }" % ", ".join(B.lua_str(n) for n in param_names))
        w("M.input_names = { %s }" % ", ".join(B.lua_str(n) for n in input_params))
        if ext:
            w("M.globals = { %s }" % ", ".join(B.lua_str(n) for n in ext))
        w("")
        w("function M.reset()")
        w("  s = {}")
        w("  held = {}")
        w("  v = {}")
        w("  _last_t = nil")
        w("  init_state(s)")
        w("  return M")
        w("end")
        w("")

        # ---- the flat function ---------------------------------------------
        w("function %s(%s)" % (name, ", ".join(param_names)))
        w("  if t == nil then t = 0.0 end")
        w("  local dt = 0.0                 -- step derived from the caller's time")
        w("  if _last_t ~= nil then")
        w("    dt = t - _last_t")
        w("    if dt < 0.0 then dt = 0.0 end")
        w("  end")
        w("  _last_t = t")
        if global_params:
            w("  local g = { %s }"
              % ", ".join("[%s] = %s" % (B.lua_str(k), p) for k, p in global_params))
        else:
            w("  local g = {}                   -- no external globals in this model")
        w("")
        for k, pname in enumerate(input_params):
            w("  local in%d = rt.sig(%s)" % (k + 1, pname))
        if input_params:
            w("")
        if not has_while:
            w("  v = {}   -- fresh signal table each call (no While regions)")
        w("  -- ---------------- output pass (topological order) ----------------")
        if has_while:
            for u in self.unit_order:
                if u[0] == "b":
                    self._emit_block_output(w, code[u[1]], "  ")
                else:
                    self._emit_while(w, code, u[1])
        else:
            for bid in order:
                self._emit_block_output(w, code[bid], "  ")
        w("")
        w("  -- ---------------- state update pass ----------------")
        wrote_update = False
        if has_while:
            for u in self.unit_order:
                if u[0] != "b":
                    continue
                ctx = code[u[1]]
                if not ctx.update_lines:
                    continue
                wrote_update = True
                self._emit_block_update(w, ctx, "  ")
        else:
            for bid in order:
                ctx = code[bid]
                if not ctx.update_lines:
                    continue
                wrote_update = True
                self._emit_block_update(w, ctx, "  ")
        if not wrote_update:
            w("  -- (no state updates)")
        w("")
        outs = [self.driver_expr(d) for d in flat.outputs]
        if n_outputs == 1:
            w("  return %s" % outs[0])
        else:
            w("  return %s   -- %d outputs" % (", ".join(outs), n_outputs))
        w("end")
        w("")
        w("M.fn = %s" % name)
        w("return M")
        w("")
        return "\n".join(out)


# ----------------------------------------------------------------------------
# convenience entry point
# ----------------------------------------------------------------------------

def compile_model(model_path: str, subsystem: Optional[str] = None,
                  env: Optional[Dict] = None, dt: float = DEFAULT_DT,
                  source_label: Optional[str] = None,
                  flat_function: bool = False, func_name: str = "") -> str:
    """Load ``model_path``, select an optional subsystem and return Lua source.

    With ``flat_function=True`` emit a plain callable function whose persistent
    state lives in module-level locals; otherwise emit the new/step object API.
    """
    root = load_model(model_path)
    scope_system, scope_path = find_scope_system(root, subsystem)
    flat = flatten(root, scope_system, scope_path, source=model_path, env=env)
    label = source_label if source_label is not None else os.path.basename(model_path)
    gen = LuaGenerator(flat, env=env, dt=dt, source_label=label)
    if flat_function:
        return gen.generate_function(func_name=func_name)
    return gen.generate()
