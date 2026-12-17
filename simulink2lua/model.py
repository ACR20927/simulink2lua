"""Model IR: blocks, lines, systems and loading of ``.mdl`` / ``.slx`` files."""
from __future__ import annotations

import os
import re
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from . import mdl_parser
from .errors import ModelError, ParseError
from .matlab_expr import coerce, to_matrix
from .mdl_parser import Node

__all__ = [
    "Block", "Line", "System", "load_model", "find_scope_system",
    "block_ports", "parse_signs", "SINK_TYPES", "CONTROL_BLOCK_TYPES",
]

#: Blocks without input ports.
SOURCE_TYPES = {
    "Constant", "Ground", "Clock", "DigitalClock", "Step", "Ramp", "Sin",
    "Sine Wave", "PulseGenerator", "Pulse Generator", "Pulse",
    "DiscretePulseGenerator", "RandomNumber", "Random Number", "From",
    "Inport", "Outport",
}

#: Blocks that only consume signals; they produce no code.
SINK_TYPES = {
    "Scope", "Display", "ToWorkspace", "To Workspace", "ToFile", "To File",
    "Terminator", "Goto", "From", "GotoTagVisibility", "FloatingScope",
    "Record", "ScopeBlock", "StopSimulation", "Assertion",
}

#: Blocks that turn a subsystem into a conditionally executed one.
CONTROL_BLOCK_TYPES = {
    "Enable", "Trigger", "ActionPort", "ForIterator", "WhileIterator",
    "EnablePort", "TriggerPort", "IteratorPort", "ResetPort",
}


@dataclass
class Block:
    name: str
    block_type: str
    params: Dict[str, Any]
    path: str = ""
    system: Optional["System"] = None

    def __repr__(self):
        return "Block(%r, %r)" % (self.path or self.name, self.block_type)

    @property
    def is_subsystem(self) -> bool:
        return self.system is not None

    def has(self, key: str) -> bool:
        return key in self.params and self.params[key] not in (None, "")

    def param(self, key: str, default: Any = None) -> Any:
        v = self.params.get(key, default)
        return default if v is None else v


@dataclass
class Line:
    src_block: str
    src_port: int
    dst_block: str
    dst_port: int


@dataclass
class System:
    name: str
    path: str
    blocks: Dict[str, Block] = field(default_factory=dict)
    lines: List[Line] = field(default_factory=list)

    def __repr__(self):
        return "System(%r, %d blocks)" % (self.path or self.name, len(self.blocks))


# ----------------------------------------------------------------------------
# parameter helpers shared with netlist / codegen
# ----------------------------------------------------------------------------

def _first(value: Any, default: Any = None) -> Any:
    if isinstance(value, list):
        return value[0] if value else default
    return value


def parse_signs(block: Block) -> List[int]:
    """Return the per-input signs (+1/-1) of a Sum/Add block."""
    raw = _first(block.params.get("Inputs"))
    if raw is None:
        return [1, 1]
    if isinstance(raw, (int, float)):
        return [1] * max(int(raw), 1)
    if isinstance(raw, list):
        raw = "".join(str(x) for x in raw)
    s = str(raw).strip()
    if re.fullmatch(r"\d+", s):
        return [1] * max(int(s), 1)
    signs = [1 if ch == "+" else -1 for ch in s if ch in "+-"]
    return signs or [1, 1]


def _port_pair(raw: Any) -> Optional[Tuple[int, int]]:
    if raw is None or isinstance(raw, (int, float)):
        return None
    if isinstance(raw, str):
        nums = re.findall(r"-?\d+", raw)
        if len(nums) >= 2:
            return int(nums[0]), int(nums[1])
        return None
    if isinstance(raw, (list, tuple)):
        flat: List[int] = []

        def rec(x):
            if isinstance(x, (list, tuple)):
                for y in x:
                    rec(y)
            elif isinstance(x, bool):
                pass
            elif isinstance(x, (int, float)):
                flat.append(int(round(x)))
            elif isinstance(x, str):
                for tok in re.findall(r"-?\d+", x):
                    flat.append(int(tok))

        rec(raw)
        if len(flat) >= 2:
            return flat[0], flat[1]
    return None


def _int_value(raw: Any, default: int) -> int:
    raw = _first(raw)
    if raw is None:
        return default
    if isinstance(raw, bool):
        return int(raw)
    if isinstance(raw, (int, float)):
        return int(round(raw))
    if isinstance(raw, list):
        raw = raw[0] if raw else default
        return _int_value(raw, default)
    nums = re.findall(r"-?\d+", str(raw))
    return int(nums[0]) if nums else default


def _count_inputs(raw: Any, default: int = 2) -> int:
    raw = _first(raw)
    if raw is None:
        return default
    if isinstance(raw, (int, float)) and not isinstance(raw, bool):
        return max(int(round(raw)), 1)
    if isinstance(raw, list):
        s = "".join(str(x) for x in raw)
    else:
        s = str(raw)
    s = s.strip()
    if re.fullmatch(r"\d+", s):
        return max(int(s), 1)
    # strings such as "++", "+-+", "**", "*/"
    core = re.sub(r"[^+\-*/]", "", s)
    return max(len(core), 1)


def block_ports(block: Block, env: Optional[Dict[str, Any]] = None) -> Tuple[int, int]:
    """Return ``(number_of_input_ports, number_of_output_ports)``.

    The explicit ``Ports`` parameter (or ``PortCounts`` from .slx) wins;
    otherwise the port count is inferred from the block parameters.
    """
    if block.is_subsystem:
        sys = block.system
        n_in = max([_port_number(b) for b in sys.blocks.values() if b.block_type == "Inport"] or [0])
        n_out = max([_port_number(b) for b in sys.blocks.values() if b.block_type == "Outport"] or [0])
        return n_in, n_out

    pair = _port_pair(block.params.get("Ports"))
    if pair is not None:
        return pair

    t = block.block_type
    p = block.params
    if t in ("Sum", "Add"):
        return len(parse_signs(block)), 1
    if t == "Product":
        return _count_inputs(p.get("Inputs", 2)), 1
    if t == "Divide":
        return _count_inputs(p.get("Inputs", "*/"), 2), 1
    if t in ("Mux", "BusCreator"):
        return _int_value(p.get("Inputs"), 2), 1
    if t == "Concatenate":
        return _int_value(p.get("NumInputs"), 2), 1
    if t == "Demux":
        out = p.get("Outputs", 2)
        if isinstance(out, list) and out and all(isinstance(x, (int, float)) for x in out):
            return 1, len(out)
        return 1, _int_value(out, 2)
    if t == "BusSelector":
        outs = str(p.get("OutputSignals", "") or "")
        n = len([s for s in re.split(r"[,\s]+", outs.strip()) if s])
        return 1, max(n, 1)
    if t in ("Logic", "Logical Operator"):
        return _count_inputs(p.get("Inputs", 2)), 1
    if t == "Switch":
        return 3, 1
    if t == "MultiportSwitch":
        return _count_inputs(p.get("Inputs", 3)) + 1, 1
    if t == "ManualSwitch":
        return 2, 1
    if t in ("RelOp", "Relational Operator"):
        return 2, 1
    if t == "DotProduct":
        return 2, 1
    if t == "MinMax":
        return _count_inputs(p.get("Inputs", 2)), 1
    if t == "CombinatorialLogic":
        n = _int_value(p.get("NumInputs"), 0)
        if n:
            return n, 1
        table = p.get("TruthTable")
        rows = 0
        if isinstance(table, list):
            rows = len(table)
        elif isinstance(table, str):
            rows = len([r for r in re.split(r"[;\n]+", table.strip()) if r])
        if rows > 0:
            return max(int(round(_log2(rows))), 1), 1
        return 2, 1
    if t == "Selector":
        option = str(p.get("IndexOptions", p.get("IndexOption", "")) or "").strip().lower()
        return (2 if "port" in option else 1), 1
    if t in ("Lookup_n-D", "Lookup-n-D", "Lookup Table"):
        return max(_int_value(p.get("NumberOfTableDimensions"), 1), 1), 1
    if t in ("StateSpace", "State-Space"):
        try:
            B = to_matrix(coerce(p.get("B", 1.0), env))
            C = to_matrix(coerce(p.get("C", 1.0), env))
            return B.shape[1], C.shape[0]
        except Exception:
            return 1, 1
    if t == "Outport":
        return 1, 0
    if t in ("Saturation Dynamic", "SaturationDynamic"):
        return 3, 1
    if t == "DataStoreMemory":
        return 0, 0
    if t == "DataStoreRead":
        return 0, 1
    if t == "DataStoreWrite":
        return 1, 0
    if t in SOURCE_TYPES:
        return 0, 1
    return 1, 1


def _log2(n: int) -> float:
    import math
    return math.log2(n) if n > 0 else 0.0


def _port_number(block: Block) -> int:
    return max(_int_value(block.params.get("Port"), 1), 1)


# ----------------------------------------------------------------------------
# loading
# ----------------------------------------------------------------------------

def load_model(path: str) -> System:
    """Load a ``.mdl`` or ``.slx`` model and return the root :class:`System`."""
    if not os.path.exists(path):
        raise ModelError("model file not found: %s" % path)
    ext = os.path.splitext(path)[1].lower()
    if ext == ".mdl":
        from .slx_parser import is_opc_text_package
        if is_opc_text_package(path):
            # R2024b+ saves .mdl as an "OPC text package" holding the same XML
            # parts as an .slx container.
            from .slx_parser import parse_mdl_package
            return parse_mdl_package(path)
        root = mdl_parser.parse_mdl_file(path)
        sys_node = root.get("System")
        if not isinstance(sys_node, Node):
            raise ParseError("model has no 'System' section", None)
        model_name = root.get("Name") or "model"
        return _system_from_node(sys_node, parent_path="", default_name=str(model_name), source=path)
    if ext == ".slx":
        from .slx_parser import parse_slx_file
        return parse_slx_file(path)
    raise ModelError("unsupported model file %r: expected a .mdl or .slx file" % path)


def _system_from_node(node: Node, parent_path: str, default_name: str = "", source: str = "") -> System:
    name = node.get("Name") or default_name
    path = parent_path
    system = System(name=str(name), path=path)
    for bnode in node.getall("Block"):
        if not isinstance(bnode, Node):
            continue
        block = _block_from_node(bnode, parent_path)
        if block.name in system.blocks:
            raise ParseError("duplicate block name %r in %r" % (block.name, path or "<root>"))
        system.blocks[block.name] = block
    for lnode in node.getall("Line"):
        if not isinstance(lnode, Node):
            continue
        system.lines.extend(_lines_from_node(lnode))
    return system


def _join_path(parent: str, name: str) -> str:
    return "%s/%s" % (parent, name) if parent else name


def _block_from_node(bnode: Node, parent_path: str) -> Block:
    btype = str(bnode.get("BlockType", "") or "").strip()
    name = bnode.get("Name")
    if name is None:
        raise ParseError("block without a Name field", None)
    name = str(name)
    if not btype:
        raise ParseError("block %r has no BlockType" % name, None)
    path = _join_path(parent_path, name)
    params: Dict[str, Any] = {}
    sub_node: Optional[Node] = None
    for key, value in bnode.fields:
        if isinstance(value, Node):
            if key == "System" and sub_node is None:
                sub_node = value
            continue
        if key == "BlockType":
            continue
        if key not in params:
            params[key] = value
    block = Block(name=name, block_type=btype, params=params, path=path)
    if sub_node is not None:
        block.system = _system_from_node(sub_node, parent_path=path, default_name=name)
    return block


def _lines_from_node(lnode: Node) -> List[Line]:
    src_block = lnode.get("SrcBlock")
    if src_block is None:
        return []
    src_port = _int_value(lnode.get("SrcPort"), 1)
    dsts: List[Tuple[str, int]] = []

    def rec(node: Node):
        db = node.get("DstBlock")
        if db is not None:
            dp = _int_value(node.get("DstPort"), 1)
            dsts.append((str(db), dp))
        for br in node.getall("Branch"):
            if isinstance(br, Node):
                rec(br)

    rec(lnode)
    return [Line(str(src_block), src_port, db, dp) for db, dp in dsts]


# ----------------------------------------------------------------------------
# subsystem lookup
# ----------------------------------------------------------------------------

def find_scope_system(root: System, path: Optional[str]) -> Tuple[System, str]:
    """Resolve ``path`` (e.g. ``"Controller"`` or ``"Plant/Controller"``) to a
    subsystem inside ``root``.  Returns ``(system, relative_path)``.
    """
    if not path or path.strip() in ("", ".", "/"):
        return root, ""
    cleaned = path.strip().strip("/")
    parts = [p for p in re.split(r"[/\\]+", cleaned) if p]

    sysm = root
    ok = True
    for part in parts:
        b = sysm.blocks.get(part)
        if b is None or not b.is_subsystem:
            ok = False
            break
        sysm = b.system
    if ok:
        return sysm, "/".join(parts)

    # fall back to (unique) name / path-suffix matching
    matches: Dict[str, Block] = {}

    def walk(system: System, prefix: str):
        for b in system.blocks.values():
            if b.is_subsystem:
                p = _join_path(prefix, b.name)
                if p == cleaned or b.name == cleaned or p.endswith("/" + cleaned):
                    matches[p] = b
                walk(b.system, p)

    walk(root, "")
    if len(matches) == 1:
        p, b = next(iter(matches.items()))
        return b.system, p
    if len(matches) > 1:
        raise ModelError("subsystem %r is ambiguous: matches %s" % (path, ", ".join(sorted(matches))))
    available = sorted(matches) or _list_subsystems(root)
    hint = (" available subsystems: " + ", ".join(available)) if available else " (the model contains no subsystems)"
    raise ModelError("subsystem %r not found;%s" % (path, hint))


def _list_subsystems(root: System) -> List[str]:
    out: List[str] = []

    def walk(system: System, prefix: str):
        for b in system.blocks.values():
            if b.is_subsystem:
                p = _join_path(prefix, b.name)
                out.append(p)
                walk(b.system, p)

    walk(root, "")
    return out
