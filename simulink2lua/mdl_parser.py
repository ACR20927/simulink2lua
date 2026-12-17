"""A tolerant parser for Simulink's legacy text model format (``.mdl``).

The format is a tree of ``Name { key value ... }`` nodes, for example::

    Model {
      Name  "demo"
      System {
        Name  "demo"
        Block {
          BlockType  Gain
          Name       "Kp"
          Ports      [1, 1]
          Gain       "2.5"
        }
        Line {
          SrcBlock  "In1"
          SrcPort   1
          DstBlock  "Kp"
          DstPort   1
        }
      }
    }

The parser is deliberately generic: it only knows about tokens, nodes and
arrays.  Semantic interpretation happens in :mod:`simulink2lua.model`.
"""
from __future__ import annotations

import re
from typing import Any, List, Optional, Tuple

from .errors import ParseError

__all__ = ["Node", "parse_mdl", "parse_mdl_file"]


class Node:
    """A ``Kind { field value ... }`` node with ordered, repeatable fields."""

    __slots__ = ("kind", "fields")

    def __init__(self, kind: str):
        self.kind = kind
        self.fields: List[Tuple[str, Any]] = []

    def get(self, key: str, default: Any = None) -> Any:
        for k, v in self.fields:
            if k == key:
                return v
        return default

    def getall(self, key: str) -> List[Any]:
        return [v for k, v in self.fields if k == key]

    def has(self, key: str) -> bool:
        return any(k == key for k, _ in self.fields)

    def keys(self):
        return [k for k, _ in self.fields]

    def __repr__(self):
        return "Node(%s, %d fields)" % (self.kind, len(self.fields))


_NUM_RE = re.compile(r"^[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?$")


class _Token:
    __slots__ = ("kind", "value", "start", "end", "line")

    def __init__(self, kind, value, start, end, line):
        self.kind = kind      # NL | STR | NUM | PUNCT | WORD | EOF
        self.value = value
        self.start = start
        self.end = end
        self.line = line

    def __repr__(self):
        return "Tok(%s,%r)" % (self.kind, self.value)


def _lex(text: str) -> List[_Token]:
    tokens: List[_Token] = []
    i = 0
    n = len(text)
    line = 1
    at_line_start = True  # only whitespace seen since the last newline
    while i < n:
        c = text[i]
        if c == "\n":
            tokens.append(_Token("NL", "\n", i, i + 1, line))
            line += 1
            i += 1
            at_line_start = True
            continue
        if c in " \t\r":
            i += 1
            continue
        if c == "#" or (c == "%" and at_line_start):
            # comment to end of line
            j = text.find("\n", i)
            if j < 0:
                i = n
            else:
                i = j
            continue
        at_line_start = False
        if c == '"':
            j = i + 1
            buf = []
            while True:
                if j >= n:
                    raise ParseError("unterminated string", line)
                ch = text[j]
                if ch == '"':
                    if j + 1 < n and text[j + 1] == '"':
                        buf.append('"')
                        j += 2
                        continue
                    j += 1
                    break
                if ch == "\n":
                    line += 1
                buf.append(ch)
                j += 1
            tokens.append(_Token("STR", "".join(buf), i, j, line))
            i = j
            continue
        if c in "{}[],;":
            tokens.append(_Token("PUNCT", c, i, i + 1, line))
            i += 1
            continue
        # number (optionally signed) or bare word
        m = re.match(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?(?![A-Za-z_])", text[i:])
        if m:
            raw = m.group(0)
            tokens.append(_Token("NUM", float(raw), i, i + len(raw), line))
            i += len(raw)
            continue
        j = i
        while j < n and text[j] not in ' \t\r\n{}[],;"':
            if text[j] == "%" or text[j] == "#":
                break
            j += 1
        if j == i:
            raise ParseError("unexpected character %r" % c, line)
        tokens.append(_Token("WORD", text[i:j], i, j, line))
        i = j
    tokens.append(_Token("EOF", None, n, n, line))
    return tokens


class _MdlParser:
    def __init__(self, text: str, source: str = "<memory>"):
        self.text = text
        self.source = source
        self.tokens = _lex(text)
        self.i = 0

    # -- helpers -------------------------------------------------------------
    def peek(self) -> _Token:
        return self.tokens[self.i]

    def peek_at(self, k: int) -> _Token:
        j = min(self.i + k, len(self.tokens) - 1)
        return self.tokens[j]

    def advance(self) -> _Token:
        tok = self.tokens[self.i]
        if tok.kind != "EOF":
            self.i += 1
        return tok

    def skip_newlines(self):
        while self.peek().kind == "NL":
            self.advance()

    def peek_non_newline(self) -> _Token:
        j = self.i
        while self.tokens[j].kind == "NL":
            j += 1
        return self.tokens[j]

    def error(self, message: str, tok: Optional[_Token] = None):
        tok = tok or self.peek()
        raise ParseError("%s (in %s)" % (message, self.source), tok.line)

    # -- grammar -------------------------------------------------------------
    def parse_document(self) -> Node:
        self.skip_newlines()
        tok = self.peek()
        if tok.kind != "WORD":
            self.error("expected a top-level declaration such as 'Model {'", tok)
        kind = tok.value
        self.advance()
        self.skip_newlines()
        if self.peek().value != "{":
            self.error("expected '{' after %r" % kind)
        self.advance()
        node = self.parse_node_body(kind)
        self.skip_newlines()
        if self.peek().kind != "EOF":
            self.error("unexpected trailing content %r" % (self.peek().value,))
        return node

    def parse_node_body(self, kind: str) -> Node:
        node = Node(kind)
        while True:
            self.skip_newlines()
            tok = self.peek()
            if tok.kind == "EOF":
                self.error("unexpected end of file inside %r" % kind, tok)
            if tok.kind == "PUNCT" and tok.value == "}":
                self.advance()
                return node
            if tok.kind not in ("WORD", "STR"):
                self.error("expected a field name, found %r" % (tok.value,), tok)
            key = tok.value
            self.advance()
            value = self.parse_value(key)
            node.fields.append((key, value))

    def parse_value(self, key: str):
        tok = self.peek()
        if tok.kind == "NL":
            nxt = self.peek_non_newline()
            if nxt.kind == "PUNCT" and nxt.value == "{":
                self.skip_newlines()
                self.advance()
                return self.parse_node_body(key)
            # field with no value on its line
            return ""
        if tok.kind == "PUNCT" and tok.value == "{":
            self.advance()
            return self.parse_node_body(key)
        if tok.kind == "PUNCT" and tok.value == "[":
            return self.parse_array()
        if tok.kind == "STR":
            self.advance()
            return tok.value
        if tok.kind == "NUM":
            return self.consume_line_value()
        if tok.kind == "WORD":
            return self.consume_line_value()
        if tok.kind == "PUNCT" and tok.value == "}":
            # empty field directly before the closing brace
            return ""
        self.error("unexpected token %r after %r" % (tok.value, key), tok)

    def consume_line_value(self):
        """Read a bare value: everything up to the end of the line."""
        first = self.peek()
        if first.kind == "EOF":
            return ""
        start = first.start
        end = first.end
        j = self.i
        while j < len(self.tokens):
            tok = self.tokens[j]
            if tok.kind in ("NL", "EOF"):
                break
            if tok.kind == "PUNCT" and tok.value in ("{", "}"):
                break
            end = tok.end
            j += 1
        self.i = j
        raw = self.text[start:end].strip()
        if not raw:
            return ""
        if _NUM_RE.match(raw):
            try:
                return float(raw)
            except ValueError:
                pass
        return raw

    def parse_array(self):
        open_tok = self.peek()
        self.advance()  # '['
        rows: List[list] = [[]]
        while True:
            tok = self.peek()
            if tok.kind == "EOF":
                self.error("unterminated '['", open_tok)
            if tok.kind == "NL":
                self.advance()
                continue
            if tok.kind == "PUNCT":
                if tok.value == "]":
                    self.advance()
                    break
                if tok.value == ";":
                    self.advance()
                    rows.append([])
                    continue
                if tok.value == ",":
                    self.advance()
                    continue
                self.error("unexpected %r inside array" % tok.value, tok)
            start = tok.start
            end = tok.end
            j = self.i
            parts = []
            if tok.kind == "NUM":
                parts.append(tok.value)
            elif tok.kind in ("STR", "WORD"):
                parts.append(tok.value)
            j += 1
            # glue adjacent tokens into one expression (e.g. 2*pi)
            while j < len(self.tokens):
                nxt = self.tokens[j]
                if nxt.start != end:
                    break
                if nxt.kind == "PUNCT" and nxt.value in ("]", ",", ";"):
                    break
                end = nxt.end
                parts.append(nxt.value if nxt.kind != "STR" else nxt.value)
                j += 1
            self.i = j
            if len(parts) == 1 and isinstance(parts[0], float):
                rows[-1].append(parts[0])
            elif len(parts) == 1:
                rows[-1].append(parts[0])
            else:
                rows[-1].append(self.text[start:end].strip())
        if len(rows) > 1 and not rows[-1]:
            rows.pop()
        if len(rows) == 1:
            return rows[0]
        return rows


def parse_mdl(text: str, source: str = "<memory>") -> Node:
    """Parse an .mdl document and return its root ``Model`` node."""
    return _MdlParser(text, source).parse_document()


def parse_mdl_file(path: str) -> Node:
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        text = fh.read()
    return parse_mdl(text, source=path)
