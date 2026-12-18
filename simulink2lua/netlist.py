"""Flatten a (possibly nested) Simulink subsystem hierarchy into a signal
netlist that the code generator can consume.

After flattening:

* virtual subsystems (and their Inport/Outport blocks) are gone,
* every remaining block has one entry per input port naming the signal that
  drives it (``("in", k)`` for a scope input, ``("blk", id, port0)`` for a
  block output, ``None`` when unconnected),
* From/Goto pairs are resolved by tag (inner scopes shadow outer ones),
* sink blocks (Scope, Display, Goto, Terminator, ...) are dropped.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from .errors import ModelError, ParamError, UnsupportedBlockError
from .matlab_expr import ExprError, coerce, to_vector
from .model import (
    Block, System, SINK_TYPES, CONTROL_BLOCK_TYPES, block_ports, _port_number, _int_value,
)

__all__ = ["Driver", "FlatBlock", "FlatNetlist", "flatten"]

Driver = Optional[Tuple]   # None | ("in", k) | ("blk", id, port0)


@dataclass
class FlatBlock:
    id: int
    block: Block
    path: str
    inputs: List[Driver]
    #: Drivers of the Enable signals of the Enabled Subsystems enclosing this
    #: block (empty for ordinary blocks).  The block only executes while every
    #: guard is strictly greater than zero.
    guards: List[Driver] = field(default_factory=list)
    #: Id of the enclosing While Iterator region, or None for ordinary blocks.
    loop_id: Optional[int] = None
    #: Data store binding for DataStoreRead/DataStoreWrite:
    #: ("local", store_id) for a Data Store Memory visible in this scope, or
    #: ("global", name) for an external global variable (passed as step parameter).
    store: Optional[Tuple[str, object]] = None


@dataclass
class DataStore:
    """A local data store declared by a Data Store Memory block."""
    id: int
    name: str
    initial: List[float]
    path: str


@dataclass
class WhileRegion:
    """A While Iterator Subsystem: its body blocks execute repeatedly."""
    id: int
    path: str
    control_block: Block
    loop_type: str            # "while" | "do-while"
    max_iters: int            # -1 means "no explicit limit"
    reset_states: bool        # ResetStates == "reset"
    cond: Driver              # cond input (WhileIterator port 1)
    ic: Optional[Driver]      # IC input (WhileIterator port 2, while type only)
    count_id: Optional[int] = None   # synthetic block for ShowIterationPort


@dataclass
class FlatNetlist:
    source: str
    scope_path: str
    blocks: List[FlatBlock]
    n_inputs: int
    outputs: List[Driver]
    while_regions: Dict[int, WhileRegion] = field(default_factory=dict)
    stores: List[DataStore] = field(default_factory=list)
    warnings: List[str] = None
    #: Inport names in port order (1-based index -> name), used by the flat
    #: function code-generation style to name positional parameters.
    input_names: List[str] = field(default_factory=list)

    def __post_init__(self):
        if self.warnings is None:
            self.warnings = []
        if self.while_regions is None:
            self.while_regions = {}
        if self.stores is None:
            self.stores = []

    def describe(self) -> str:
        lines = ["scope: %s" % (self.scope_path or "<root model>"),
                 "inputs: %d   outputs: %d   blocks: %d" % (self.n_inputs, len(self.outputs), len(self.blocks))]
        for rid in sorted(self.while_regions):
            r = self.while_regions[rid]
            lines.append("  while[%d] %s (%s, MaxIters=%s%s)" % (
                rid, r.path, r.loop_type, r.max_iters,
                ", reset states" if r.reset_states else ""))
        for st in self.stores:
            lines.append("  store[%d] %s (init %s)" % (st.id, st.name, st.initial))
        for fb in self.blocks:
            args = ", ".join(_fmt_driver(d) for d in fb.inputs)
            if fb.guards:
                args += "  [enabled by %s]" % ", ".join(_fmt_driver(g) for g in fb.guards)
            if fb.loop_id is not None:
                args += "  [in while %d]" % fb.loop_id
            if fb.store is not None:
                kind, target = fb.store
                args += "  [store %s]" % (target if kind == "local" else "global:" + str(target))
            lines.append("  [%3d] %-20s %-28s (%s)" % (fb.id, fb.path, fb.block.block_type, args))
        for k, d in enumerate(self.outputs):
            lines.append("  out%d <- %s" % (k + 1, _fmt_driver(d)))
        return "\n".join(lines)


def _fmt_driver(drv: Driver) -> str:
    if drv is None:
        return "-"
    if drv[0] == "in":
        return "in%d" % (drv[1] + 1)
    return "b%d.%d" % (drv[1], drv[2] + 1)


class _Builder:
    def __init__(self, env=None):
        self.env = env or {}
        self.block_ids: Dict[int, int] = {}
        self.flat_blocks: Dict[int, FlatBlock] = {}
        self.warnings: List[str] = []
        self.global_gotos: Dict[str, Tuple[Tuple[Block, ...], str, int]] = {}
        self.while_regions: Dict[int, WhileRegion] = {}
        self.stores: List[DataStore] = []
        self.external_stores = set()
        self.root_scope = None
        self._counter = 0
        self._while_counter = 0

    def next_while_id(self) -> int:
        self._while_counter += 1
        return self._while_counter

    # -- global Goto tags ------------------------------------------------------
    def scan_global_gotos(self, system: System, chain: Tuple[Block, ...] = ()):
        for b in system.blocks.values():
            if b.block_type == "Goto":
                vis = str(b.params.get("TagVisibility", "") or "local").strip().lower()
                if vis != "global":
                    continue
                tag = str(b.params.get("GotoTag", "") or "")
                src = None
                for line in system.lines:
                    if line.dst_block == b.name and line.dst_port == 1:
                        src = (line.src_block, line.src_port - 1)
                        break
                if src is not None:
                    self.global_gotos[tag] = (chain, src[0], src[1])
            elif b.is_subsystem:
                self.scan_global_gotos(b.system, chain + (b,))

    def scope_for_chain(self, chain):
        scope = self.root_scope
        for blk in chain:
            scope = scope.child(blk)
        return scope

    def find_global_goto(self, tag: str, requester: "_Scope"):
        entry = self.global_gotos.get(tag)
        if entry is None:
            return None
        chain, src, sp = entry
        try:
            scope = self.scope_for_chain(chain)
        except ModelError:
            self.warnings.append(
                "From block in %r: global Goto tag %r could not be resolved" % (requester.path or "<root>", tag))
            return None
        return scope, src, sp

    def number(self, system: System):
        for b in system.blocks.values():
            if b.is_subsystem:
                self.number(b.system)
            elif b.block_type in ("Inport", "Outport", "DataStoreMemory"):
                continue
            elif b.block_type in SINK_TYPES or b.block_type in CONTROL_BLOCK_TYPES:
                continue
            else:
                self._counter += 1
                self.block_ids[id(b)] = self._counter

    def add_internal(self, block_type: str, name: str, path: str,
                     inputs: List[Driver], guards: List[Driver],
                     loop_id: Optional[int] = None, params: Optional[Dict] = None) -> int:
        """Register a compiler-internal block (not present in the model file)."""
        self._counter += 1
        bid = self._counter
        blk = Block(name=name, block_type=block_type, params=dict(params or {}), path=path)
        self.flat_blocks[bid] = FlatBlock(bid, blk, path, inputs, list(guards), loop_id)
        return bid

    def collect(self, scope: "_Scope"):
        for b in scope.system.blocks.values():
            bt = b.block_type
            if bt in ("Inport", "Outport", "DataStoreMemory"):
                continue
            if bt in CONTROL_BLOCK_TYPES:
                if bt in ("Enable", "EnablePort"):
                    # The Enable port itself produces no signal; it becomes the
                    # guard of every block inside the subsystem.
                    val = str(b.params.get("StatesWhenEnabling", "held") or "held").strip().lower()
                    if val != "held":
                        raise UnsupportedBlockError([(
                            b.path, bt,
                            "StatesWhenEnabling=%r is not supported (only 'held')" % val)])
                    continue
                if bt == "WhileIterator":
                    # Consumed by the While Iterator region of this scope.
                    if scope.while_region is None:
                        raise UnsupportedBlockError([(
                            b.path, bt,
                            "a While Iterator block is only supported inside a subsystem it controls")])
                    continue
                raise UnsupportedBlockError([(
                    b.path, bt,
                    "only Enabled Subsystems and While Iterator Subsystems are supported; "
                    "triggered / action / reset control ports cannot be flattened",
                )])
            if b.is_subsystem:
                self.collect(scope.child(b))
                continue
            if bt in SINK_TYPES:
                continue
            bid = self.block_ids.get(id(b))
            if bid is None:
                continue
            n_in, _ = block_ports(b, self.env)
            inputs = [scope.resolve(b.name, p) for p in range(n_in)]
            binding = None
            if bt in ("DataStoreRead", "DataStoreWrite"):
                name = str(b.params.get("DataStoreName", "A") or "A")
                indexing = str(b.params.get("EnableIndexing", "off") or "off").strip().lower()
                if indexing in ("on", "true", "1"):
                    raise UnsupportedBlockError([(
                        b.path, bt,
                        "indexed data store access (EnableIndexing=on) is not supported")])
                store = scope.lookup_store(name)
                if store is not None:
                    binding = ("local", store.id)
                else:
                    binding = ("global", name)
                    self.external_stores.add(name)
            self.flat_blocks[bid] = FlatBlock(bid, b, b.path, inputs, list(scope.guards),
                                              scope.loop_id, binding)


class _Scope:
    def __init__(self, builder: _Builder, system: System, path: str,
                 in_drivers: List[Driver], parent: Optional["_Scope"] = None,
                 guards: Optional[List[Driver]] = None, loop_id: Optional[int] = None):
        self.builder = builder
        self.system = system
        self.path = path
        self.in_drivers = in_drivers
        self.parent = parent
        #: Enable-signal drivers of the Enabled Subsystems enclosing this scope.
        self.guards: List[Driver] = list(guards or [])
        #: Enclosing While Iterator region id (None outside while regions).
        self.loop_id: Optional[int] = loop_id
        self.while_region: Optional[WhileRegion] = None
        self._while_count_id: Optional[int] = None
        self.dst: Dict[Tuple[str, int], Tuple[str, int]] = {}
        self.goto: Dict[str, Tuple[str, int]] = {}
        self.inports: Dict[int, Block] = {}
        self.outports: Dict[int, Block] = {}
        self._children: Dict[str, "_Scope"] = {}
        self._child_busy = set()
        self._out_drivers: Dict[int, Driver] = {}
        self._out_busy = set()
        self._busy = set()
        self.data_stores: Dict[str, DataStore] = self._register_stores()

        where = path or "<root>"
        for b in system.blocks.values():
            if b.block_type == "Inport":
                self.inports[_port_number(b)] = b
            elif b.block_type == "Outport":
                self.outports[_port_number(b)] = b
        for line in system.lines:
            key = (line.dst_block, line.dst_port - 1)
            if key in self.dst:
                raise ModelError(
                    "block %r input %d in system %r is connected to more than one line"
                    % (line.dst_block, line.dst_port, where))
            self.dst[key] = (line.src_block, line.src_port - 1)
        for b in system.blocks.values():
            if b.block_type == "Goto":
                tag = str(b.params.get("GotoTag", "") or "")
                vis = str(b.params.get("TagVisibility", "") or "local").strip().lower()
                src = self.dst.get((b.name, 0))
                if src is not None:
                    self.goto[tag] = (src[0], src[1], vis)

    def _register_stores(self) -> Dict[str, DataStore]:
        stores: Dict[str, DataStore] = {}
        for b in self.system.blocks.values():
            if b.block_type != "DataStoreMemory":
                continue
            name = str(b.params.get("DataStoreName", "A") or "A")
            raw = b.params.get("InitialValue", 0.0)
            if raw in (None, ""):
                raw = 0.0
            try:
                val = coerce(raw, self.builder.env)
                init = [float(x) for x in to_vector(val)]
            except (ExprError, Exception) as exc:  # noqa: B014 - normalize error text
                raise ParamError("%s (DataStoreMemory): invalid InitialValue %r: %s"
                                 % (b.path, raw, exc))
            self.builder._counter += 1
            store = DataStore(id=self.builder._counter, name=name, initial=init, path=b.path)
            stores[name] = store
            self.builder.stores.append(store)
        return stores

    def lookup_store(self, name: str) -> Optional[DataStore]:
        scope: Optional["_Scope"] = self
        while scope is not None:
            st = scope.data_stores.get(name)
            if st is not None:
                return st
            scope = scope.parent
        return None

    # -- signal resolution ---------------------------------------------------
    def resolve(self, blockname: str, port0: int) -> Driver:
        src = self.dst.get((blockname, port0))
        if src is None:
            return None
        return self._resolve_src(src[0], src[1])

    def _resolve_src(self, name: str, port0: int) -> Driver:
        where = self.path or "<root>"
        key = (name, port0)
        if key in self._busy:
            raise ModelError(
                "signal routing cycle around block %r in system %r "
                "(check From/Goto tags and subsystem ports)" % (name, where))
        b = self.system.blocks.get(name)
        if b is None:
            raise ModelError("line references unknown block %r in system %r" % (name, where))
        bt = b.block_type
        if bt == "Inport":
            idx = _port_number(b) - 1
            if 0 <= idx < len(self.in_drivers):
                return self.in_drivers[idx]
            raise ModelError("Inport %r (port %d) in %r is not connected to anything"
                             % (b.name, idx + 1, where))
        self._busy.add(key)
        try:
            if bt == "From":
                return self._resolve_from(b)
            if bt == "WhileIterator":
                if self._while_count_id is not None and port0 == 0:
                    return ("blk", self._while_count_id, 0)
                raise ModelError(
                    "While Iterator block %r in %r cannot be used as a signal source "
                    "(turn on 'Show iteration number port')" % (name, where))
            if b.is_subsystem:
                return self.child(b).out_driver(port0)
            if bt in ("Goto", "GotoTagVisibility", "Outport"):
                raise ModelError("block %r (%s) in %r does not provide an output signal"
                                 % (name, bt, where))
            bid = self.builder.block_ids.get(id(b))
            if bid is None:
                raise ModelError("block %r (%s) in %r is used as a signal source but is not compiled"
                                 % (name, bt, where))
            return ("blk", bid, port0)
        finally:
            self._busy.discard(key)

    def _resolve_from(self, b: Block) -> Driver:
        tag = str(b.params.get("GotoTag", "") or "")
        scope: Optional[_Scope] = self
        while scope is not None:
            entry = scope.goto.get(tag)
            if entry is not None:
                src_name, src_port, vis = entry
                if scope is self or vis in ("scoped", "global"):
                    return scope._resolve_src(src_name, src_port)
            scope = scope.parent
        target = self.builder.find_global_goto(tag, self)
        if target is not None:
            scope, src_name, src_port = target
            return scope._resolve_src(src_name, src_port)
        # Simulink treats a From block with no visible matching Goto as 0
        # (default GotoTagVisibility is "local").
        self.builder.warnings.append(
            "From block %r in %r: no Goto block with tag %r is visible (signal treated as 0)"
            % (b.name, self.path or "<root>", tag))
        return None

    def child(self, b: Block) -> "_Scope":
        c = self._children.get(b.name)
        if c is not None:
            return c
        if b.name in self._child_busy:
            raise ModelError("recursive descent into subsystem %r" % b.path)
        self._child_busy.add(b.name)
        try:
            sub = b.system
            ports = sorted(_port_number(x) for x in sub.blocks.values() if x.block_type == "Inport")
            n_in = ports[-1] if ports else 0
            in_drivers = [self.resolve(b.name, k) for k in range(n_in)]
            guards = list(self.guards)
            enable_blocks = [x for x in sub.blocks.values() if x.block_type in ("Enable", "EnablePort")]
            if len(enable_blocks) > 1:
                raise UnsupportedBlockError([
                    (x.path, x.block_type, "subsystems with more than one Enable port are not supported")
                    for x in enable_blocks])
            if enable_blocks:
                for x in sub.blocks.values():
                    if x.block_type == "Outport":
                        owd = str(x.params.get("OutputWhenDisabled", "held") or "held").strip().lower()
                        if owd != "held":
                            raise UnsupportedBlockError([(
                                x.path, x.block_type,
                                "OutputWhenDisabled=%r is not supported (only 'held')" % owd)])
                # Simulink numbers the data inports 1..n and puts the Enable port
                # right after them, so its zero-based port index is n_in.
                guards.append(self.resolve(b.name, n_in))
            c = _Scope(self.builder, sub, b.path, in_drivers, parent=self, guards=guards,
                       loop_id=self.loop_id)
            while_blocks = [x for x in sub.blocks.values() if x.block_type == "WhileIterator"]
            if len(while_blocks) > 1:
                raise UnsupportedBlockError([
                    (x.path, x.block_type,
                     "subsystems with more than one While Iterator block are not supported")
                    for x in while_blocks])
            if while_blocks:
                wb = while_blocks[0]
                if self.loop_id is not None:
                    raise UnsupportedBlockError([(
                        wb.path, wb.block_type,
                        "nested While Iterator subsystems are not supported")])
                region = self._make_while_region(c, b, wb)
                c.loop_id = region.id
                c.while_region = region
                self.builder.while_regions[region.id] = region
        finally:
            self._child_busy.discard(b.name)
        self._children[b.name] = c
        return c

    def _make_while_region(self, c: "_Scope", b: Block, wb: Block) -> WhileRegion:
        loop_type = str(wb.params.get("WhileBlockType", "while") or "while").strip().lower()
        if loop_type not in ("while", "do-while"):
            raise UnsupportedBlockError([(
                wb.path, wb.block_type, "WhileBlockType=%r is not supported" % loop_type)])
        states = str(wb.params.get("ResetStates", "held") or "held").strip().lower()
        if states not in ("held", "reset"):
            raise UnsupportedBlockError([(
                wb.path, wb.block_type, "ResetStates=%r is not supported" % states)])
        max_iters = _int_value(wb.params.get("MaxIters", 5), 5)
        if max_iters == 0 or max_iters < -1:
            raise UnsupportedBlockError([(
                wb.path, wb.block_type,
                "MaxIters=%r is not valid (use -1 or a positive integer)" % wb.params.get("MaxIters"))])
        show_iter = str(wb.params.get("ShowIterationPort", "off") or "off").strip().lower() in ("on", "true", "1")

        n_ports, _ = block_ports(wb, self.builder.env)
        cond = c.resolve(wb.name, 0)
        ic = None
        if loop_type == "while":
            if n_ports < 2:
                raise ModelError("While Iterator %r in %r has no IC input port" % (wb.path, self.path))
            ic = c.resolve(wb.name, 1)
            if ic is None:
                raise ModelError("While Iterator %r: IC input port is not connected" % wb.path)
            if c.resolve(wb.name, 1) is None:  # pragma: no cover - defensive
                raise ModelError("While Iterator %r: IC input port is not connected" % wb.path)
        region = WhileRegion(
            id=self.builder.next_while_id(), path=b.path, control_block=wb,
            loop_type=loop_type, max_iters=max_iters,
            reset_states=(states == "reset"), cond=cond, ic=ic)
        if show_iter:
            count_id = self.builder.add_internal(
                "WhileIterCount", "<iter_count>", "%s/<iter count>" % b.path, [],
                list(c.guards), loop_id=region.id, params={"Var": "witer_%d" % region.id})
            region.count_id = count_id
            c._while_count_id = count_id
        return region

    def out_driver(self, port0: int) -> Driver:
        if port0 in self._out_drivers:
            return self._out_drivers[port0]
        port = port0 + 1
        op = self.outports.get(port)
        if op is None:
            raise ModelError("subsystem %r has no Outport block for output port %d"
                             % (self.path or "<root>", port))
        if port in self._out_busy:
            raise ModelError("combinatorial loop through output port %d of subsystem %r "
                             "(add a Unit Delay or break the direct feedthrough)"
                             % (port, self.path or "<root>"))
        self._out_busy.add(port)
        try:
            drv = self.resolve(op.name, 0)
        finally:
            self._out_busy.discard(port)
        if self.guards:
            # Outputs of an Enabled Subsystem hold their last value while the
            # subsystem is disabled.  Wrap the output in an internal hold block
            # so that even a direct Inport -> Outport wire is gated correctly.
            bid = self.builder.add_internal(
                "GatedHold", "<hold_out%d>" % port,
                "%s/<out%d hold>" % (self.path, port), [drv], self.guards, loop_id=self.loop_id)
            drv = ("blk", bid, 0)
        self._out_drivers[port0] = drv
        return drv


def flatten(root: System, scope_system: Optional[System] = None, scope_path: str = "",
            source: str = "", env=None) -> FlatNetlist:
    """Flatten ``scope_system`` (defaults to the model root) into a netlist."""
    if scope_system is None:
        scope_system = root
    inports = [b for b in scope_system.blocks.values() if b.block_type == "Inport"]
    outports = [b for b in scope_system.blocks.values() if b.block_type == "Outport"]
    n_in = max([_port_number(b) for b in inports] or [0])
    n_out = max([_port_number(b) for b in outports] or [0])

    root_enable = [b for b in scope_system.blocks.values() if b.block_type in ("Enable", "EnablePort")]
    if root_enable:
        raise UnsupportedBlockError([
            (b.path, b.block_type,
             "the selected scope is itself an Enabled Subsystem; compile its parent model instead")
            for b in root_enable])
    root_while = [b for b in scope_system.blocks.values() if b.block_type == "WhileIterator"]
    if root_while:
        raise UnsupportedBlockError([
            (b.path, b.block_type,
             "the selected scope is itself a While Iterator Subsystem; compile its parent model instead")
            for b in root_while])

    builder = _Builder(env)
    builder.number(scope_system)
    builder.scan_global_gotos(scope_system)
    root_scope = _Scope(builder, scope_system, scope_path, [("in", k) for k in range(n_in)])
    builder.root_scope = root_scope
    builder.collect(root_scope)
    outputs = [root_scope.out_driver(k) for k in range(n_out)]
    blocks = [builder.flat_blocks[i] for i in sorted(builder.flat_blocks)]
    # Inport names ordered by their port number, so input_names[k] is the
    # name of scope input k+1 (the "in", k driver).
    names_by_port = {_port_number(b): b.name for b in inports}
    input_names = [names_by_port.get(k, "u%d" % k) for k in range(1, n_in + 1)]
    return FlatNetlist(source=source, scope_path=scope_path, blocks=blocks,
                       n_inputs=n_in, outputs=outputs,
                       while_regions=dict(builder.while_regions),
                       stores=list(builder.stores),
                       warnings=list(builder.warnings),
                       input_names=input_names)
