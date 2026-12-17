"""Reader for Simulink ``.slx`` packages and R2024b+ "OPC text package" ``.mdl``
files.

Both containers hold the same XML parts.  The diagram lives in
``simulink/systems/system_root.xml`` (located through
``simulink/blockdiagram.xml``) and looks like::

    <System>
      <Block BlockType="Gain" Name="K" SID="3">
        <PortCounts in="1" out="1"/>
        <P Name="Gain">2.5</P>
      </Block>
      <Block BlockType="Reference" Name="Ramp1" SID="5">
        <P Name="SourceType">Ramp</P>
        <InstanceData>
          <P Name="slope">0.8</P>
          <P Name="start">0.2</P>
        </InstanceData>
      </Block>
      <Line>
        <P Name="Src">3#out:1</P>
        <P Name="Dst">7#in:1</P>
        <Branch><P Name="Dst">9#in:2</P></Branch>
      </Line>
    </System>

Reference blocks (``BlockType="Reference"``) are resolved to their
``SourceType`` and their ``InstanceData`` parameters are merged in.
"""
from __future__ import annotations

import os
import re
import xml.etree.ElementTree as ET
import zipfile
from typing import Dict, List, Optional, Tuple

from .errors import ParseError
from .model import Block, Line, System, _port_number

__all__ = ["parse_slx_file", "parse_mdl_package", "is_opc_text_package"]

_ROOT_PART = "simulink/systems/system_root.xml"
_BLOCKDIAGRAM_PART = "simulink/blockdiagram.xml"

_SKIP_PARAMS = {
    "Position", "ZOrder", "LibraryVersion", "SourceBlock", "SourceType",
    "ContentPreviewEnabled", "HasFrameUpgradeWarning", "SID",
}
_SKIP_PREFIXES = ("RTWMemSec",)

_BEGIN_RE = re.compile(r"(?m)^__MWOPC_PART_BEGIN__ (\S+)[ \t]*\r?\n")


def is_opc_text_package(path: str) -> bool:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            head = fh.read(4096)
    except OSError:
        return False
    return "__MWOPC_PACKAGE_BEGIN__" in head


# ----------------------------------------------------------------------------
# container reading
# ----------------------------------------------------------------------------

def _read_zip_parts(path: str) -> Dict[str, bytes]:
    try:
        with zipfile.ZipFile(path) as z:
            return {name.lstrip("/"): z.read(name) for name in z.namelist() if not name.endswith("/")}
    except zipfile.BadZipFile as exc:
        raise ParseError("invalid .slx package %s: %s" % (path, exc))


def _read_opc_text_parts(text: str, source: str) -> Dict[str, bytes]:
    matches = list(_BEGIN_RE.finditer(text))
    if not matches:
        raise ParseError("corrupt OPC text package (no parts): %s" % source)
    parts: Dict[str, bytes] = {}
    for i, m in enumerate(matches):
        name = m.group(1).lstrip("/")
        start = m.end()
        end = matches[i + 1].start() if i + 1 < len(matches) else len(text)
        parts[name] = text[start:end].encode("utf-8")
    return parts


def _load_parts(path: str) -> Dict[str, bytes]:
    with open(path, "rb") as fh:
        head = fh.read(2)
    if head == b"PK":
        return _read_zip_parts(path)
    with open(path, "r", encoding="utf-8", errors="replace", newline="") as fh:
        text = fh.read()
    return _read_opc_text_parts(text, path)


# ----------------------------------------------------------------------------
# XML helpers
# ----------------------------------------------------------------------------

def _local(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _child_elems(elem, name: str):
    return [c for c in elem if _local(c.tag) == name]


def _text(elem) -> str:
    return (elem.text or "").strip()


def _skip_param(name: str) -> bool:
    if name in _SKIP_PARAMS:
        return True
    return any(name.startswith(p) for p in _SKIP_PREFIXES)


class _Reader:
    def __init__(self, parts: Dict[str, bytes], source: str):
        self.parts = parts
        self.source = source
        self._parsed: Dict[str, ET.Element] = {}

    def part_xml(self, name: str) -> Optional[ET.Element]:
        if name in self._parsed:
            return self._parsed[name]
        data = self.parts.get(name)
        if data is None:
            return None
        try:
            root = ET.fromstring(data)
        except ET.ParseError as exc:
            raise ParseError("XML error in package part %s: %s" % (name, exc))
        self._parsed[name] = root
        return root

    def system_elem_by_ref(self, ref: str) -> Optional[ET.Element]:
        ref = ref.lstrip("/")
        if ref.endswith(".xml"):
            candidates = [ref, "simulink/systems/" + ref, "simulink/" + ref]
        else:
            candidates = ["simulink/systems/%s.xml" % ref, ref + ".xml"]
        for c in candidates:
            root = self.part_xml(c)
            if root is not None:
                return root
        return None

    def root_system_elem(self) -> ET.Element:
        ref = None
        bd = self.part_xml(_BLOCKDIAGRAM_PART)
        if bd is not None:
            for el in bd.iter():
                if _local(el.tag) == "System" and el.get("Ref"):
                    ref = el.get("Ref")
                    break
        candidates: List[str] = []
        if ref:
            candidates.append("simulink/systems/%s.xml" % ref.lstrip("/"))
        candidates.append(_ROOT_PART)
        for c in candidates:
            root = self.part_xml(c)
            if root is not None:
                return root
        # last resort: any system part
        sys_parts = sorted(k for k in self.parts if k.startswith("simulink/systems/") and k.endswith(".xml"))
        for c in sys_parts:
            root = self.part_xml(c)
            if root is not None:
                return root
        raise ParseError("no system diagram part found in %s" % self.source)

    # -- diagram construction ------------------------------------------------
    def system_from_elem(self, elem: ET.Element, path: str, default_name: str = "") -> System:
        name = default_name
        for p in _child_elems(elem, "P"):
            if p.get("Name") == "Name":
                name = _text(p) or name
        system = System(name=name, path=path)
        sid_map: Dict[str, str] = {}
        pending_lines: List[ET.Element] = []
        for child in elem:
            tag = _local(child.tag)
            if tag == "Block":
                blk, sid = self.block_from_elem(child, path)
                if blk.name in system.blocks:
                    raise ParseError("duplicate block name %r in %r" % (blk.name, path or "<root>"))
                system.blocks[blk.name] = blk
                if sid is not None:
                    sid_map[sid] = blk.name
            elif tag == "Line":
                pending_lines.append(child)
        for le in pending_lines:
            system.lines.extend(self.lines_from_elem(le, sid_map, path, system.blocks))
        return system

    def block_from_elem(self, belem: ET.Element, parent_path: str) -> Tuple[Block, Optional[str]]:
        btype = (belem.get("BlockType") or "").strip()
        name = belem.get("Name")
        sid = belem.get("SID")
        if name is None:
            raise ParseError("block without Name attribute in %r" % (parent_path or "<root>"))
        params: Dict[str, object] = {}
        port_counts: Optional[Tuple[int, int]] = None
        sub_elem: Optional[ET.Element] = None
        for child in belem:
            tag = _local(child.tag)
            if tag == "P":
                _merge_p(params, child)
            elif tag == "PortCounts":
                try:
                    port_counts = (int(child.get("in", "0") or 0), int(child.get("out", "0") or 0))
                except ValueError:
                    port_counts = None
            elif tag == "InstanceData":
                for p in _child_elems(child, "P"):
                    _merge_p(params, p)
            elif tag == "System":
                sub_elem = child
        if btype == "Reference":
            st = params.get("SourceType")
            if isinstance(st, str) and st.strip():
                btype = st.strip()
            else:
                sb = str(params.get("SourceBlock", "") or "")
                btype = sb.rstrip("/").rsplit("/", 1)[-1] or "Reference"

        clean: Dict[str, object] = {}
        for k, v in params.items():
            if _skip_param(k):
                continue
            clean[k] = v
        if port_counts is not None:
            clean["Ports"] = [port_counts[0], port_counts[1]]

        full_path = "%s/%s" % (parent_path, name) if parent_path else name
        block = Block(name=str(name), block_type=btype, params=clean, path=full_path)
        if sub_elem is not None:
            ref = sub_elem.get("Ref")
            if ref:
                target = self.system_elem_by_ref(ref)
                if target is None:
                    raise ParseError("subsystem %r references missing diagram part %r" % (full_path, ref))
                block.system = self.system_from_elem(target, full_path, default_name=str(name))
            else:
                block.system = self.system_from_elem(sub_elem, full_path, default_name=str(name))
        elif btype in ("SubSystem", "Subsystem"):
            ref = belem.get("SystemRef") or belem.get("Ref")
            if ref:
                target = self.system_elem_by_ref(ref)
                if target is not None:
                    block.system = self.system_from_elem(target, full_path, default_name=str(name))
        return block, sid

    def lines_from_elem(self, le: ET.Element, sid_map: Dict[str, str], path: str,
                        blocks: Optional[Dict[str, Block]] = None) -> List[Line]:
        src_text: Optional[str] = None
        dst_texts: List[str] = []

        def rec(node: ET.Element):
            nonlocal src_text
            for p in _child_elems(node, "P"):
                pname = p.get("Name")
                if pname == "Src" and src_text is None:
                    src_text = _text(p)
                elif pname == "Dst":
                    dst_texts.append(_text(p))
            for br in _child_elems(node, "Branch"):
                rec(br)

        rec(le)
        if not src_text or not dst_texts:
            return []
        src = _parse_endpoint(src_text, sid_map, path, self.source)
        if src is None or src[2] != "out":
            return []
        out: List[Line] = []
        for d in dst_texts:
            dst = _parse_endpoint(d, sid_map, path, self.source)
            if dst is None:
                continue
            dst_name, dst_port, dst_kind = dst
            if dst_kind == "in":
                if dst_port is None:
                    continue
                out.append(Line(src[0], src[1], dst_name, dst_port))
            elif dst_kind == "enable":
                # Enabled Subsystem: the Enable port follows the data inports,
                # i.e. its 1-based port number is (number of Inport blocks + 1).
                blk = (blocks or {}).get(dst_name)
                n_data = 0
                if blk is not None and blk.system is not None:
                    n_data = max([_port_number(x) for x in blk.system.blocks.values()
                                  if x.block_type == "Inport"] or [0])
                out.append(Line(src[0], src[1], dst_name, n_data + 1))
            # trigger / ifaction / state / reset connections are not modelled;
            # the compiler reports the control block as unsupported later.
        return out


def _merge_p(params: Dict[str, object], p: ET.Element):
    k = p.get("Name")
    if not k:
        return
    v = _text(p)
    params[k] = v


def _parse_endpoint(text: str, sid_map: Dict[str, str], path: str, source: str):
    """Return ``(block_name, port_number_or_None, kind)`` for an XML endpoint."""
    m = re.match(r"^(.+?)#(out|in|enable|trigger|ifaction|state):?(\d*)$", text.strip())
    if not m:
        return None
    sid, kind, port = m.group(1), m.group(2), m.group(3)
    name = sid_map.get(sid)
    if name is None:
        raise ParseError("line in %r references unknown block SID %r (%s)" % (path or "<root>", sid, source))
    if kind in ("out", "in"):
        if not port:
            return None
        return name, int(port), kind
    return name, None, kind


# ----------------------------------------------------------------------------
# public entry points
# ----------------------------------------------------------------------------

def parse_slx_file(path: str) -> System:
    parts = _load_parts(path)
    reader = _Reader(parts, path)
    root = reader.root_system_elem()
    stem = os.path.splitext(os.path.basename(path))[0]
    return reader.system_from_elem(root, "", default_name=stem)


def parse_mdl_package(path: str) -> System:
    with open(path, "r", encoding="utf-8", errors="replace", newline="") as fh:
        text = fh.read()
    parts = _read_opc_text_parts(text, path)
    reader = _Reader(parts, path)
    root = reader.root_system_elem()
    stem = os.path.splitext(os.path.basename(path))[0]
    return reader.system_from_elem(root, "", default_name=stem)
