"""经典 Simulink 文本模型 (.mdl) 的解析器。

负责把 ``Model { ... System { ... } }`` 文本解析成通用的 Node 树，
不做任何语义判断（语义在 compiler.py 中处理）。

支持的语法子集：
    * 注释：行首的 ``#`` 或 ``%`` 到行尾
    * 字符串：双引号内，连续两个双引号表示一个双引号字符
    * 数字：整数、小数、科学计数法（可带正负号）
    * 数组：[1, 2] / [1 2; 3 4]（逗号或空格分隔，分号分行）
    * 节：Key { 子节点... }，字段：Key value
"""
import re

__all__ = ["ParseError", "Node", "parse_mdl"]

_NUM_RE = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
_PUNCT = "{}[],;"


class ParseError(Exception):
    """模型文本语法错误。"""


class Node:
    """一个 ``Kind { key value ... }`` 节点，``fields`` 保留字段顺序与重复键。"""

    def __init__(self, kind):
        self.kind = kind
        self.fields = []

    def get(self, key, default=None):
        for k, v in self.fields:
            if k == key:
                return v
        return default

    def all(self, key):
        return [v for k, v in self.fields if k == key]

    def __repr__(self):
        return "Node(%r, %d fields)" % (self.kind, len(self.fields))


# ---------------------------------------------------------------------------
# 词法分析
# ---------------------------------------------------------------------------

def _tokenize(text):
    """把文本切成 (kind, value, line) 列表，末尾放一个 EOF 记号。"""
    tokens = []
    pos, n, line = 0, len(text), 1
    line_start = True  # 当前位置之前（本行）只有空白？
    while pos < n:
        ch = text[pos]
        if ch == "\n":
            tokens.append(("NL", "\n", line))
            line += 1
            pos += 1
            line_start = True
            continue
        if ch in " \t\r":
            pos += 1
            continue
        if line_start and ch in "#%":
            while pos < n and text[pos] != "\n":
                pos += 1
            continue
        if ch == '"':
            j = pos + 1
            buf = []
            while True:
                if j >= n:
                    raise ParseError("第 %d 行：字符串缺少结束引号" % line)
                if text[j] == '"':
                    if j + 1 < n and text[j + 1] == '"':
                        buf.append('"')
                        j += 2
                        continue
                    j += 1
                    break
                if text[j] == "\n":
                    raise ParseError("第 %d 行：字符串中不能换行" % line)
                buf.append(text[j])
                j += 1
            tokens.append(("STR", "".join(buf), line))
            pos = j
            line_start = False
            continue
        if ch in _PUNCT:
            tokens.append(("PUNCT", ch, line))
            pos += 1
            line_start = False
            continue
        m = _NUM_RE.match(text, pos)
        if m and (m.end() == n or text[m.end()] in " \t\r\n" + _PUNCT):
            tokens.append(("NUM", float(m.group(0)), line))
            pos = m.end()
            line_start = False
            continue
        # 其余连续字符作为裸词（如 off、SubSystem、Gain）
        j = pos
        while j < n and text[j] not in ' \t\r\n{}[],;"':
            j += 1
        if j == pos:
            raise ParseError("第 %d 行：无法识别的字符 %r" % (line, ch))
        tokens.append(("WORD", text[pos:j], line))
        pos = j
        line_start = False
    tokens.append(("EOF", None, line))
    return tokens


# ---------------------------------------------------------------------------
# 语法分析
# ---------------------------------------------------------------------------

class _Parser:
    def __init__(self, text):
        self.tokens = _tokenize(text)
        self.pos = 0

    def peek(self):
        return self.tokens[self.pos]

    def advance(self):
        tok = self.tokens[self.pos]
        if tok[0] != "EOF":
            self.pos += 1
        return tok

    def skip_newlines(self):
        while self.peek()[0] == "NL":
            self.advance()

    def peek_after_newlines(self):
        i = self.pos
        while self.tokens[i][0] == "NL":
            i += 1
        return self.tokens[i]

    def error(self, message, token=None):
        line = (token or self.peek())[2]
        raise ParseError("第 %d 行：%s" % (line, message))

    def parse_document(self):
        self.skip_newlines()
        tok = self.peek()
        if tok[0] != "WORD":
            self.error("文件应以 Model { ... } 开头，实际遇到 %r" % (tok[1],))
        kind = tok[1]
        self.advance()
        self.skip_newlines()
        if self.peek()[0:2] != ("PUNCT", "{"):
            self.error("此处应为 '{'")
        self.advance()
        node = self.parse_body(kind)
        self.skip_newlines()
        if self.peek()[0] != "EOF":
            self.error("文件末尾有多余内容 %r" % (self.peek()[1],))
        return node

    def parse_body(self, kind):
        node = Node(kind)
        while True:
            self.skip_newlines()
            tok = self.peek()
            if tok[0] == "EOF":
                self.error("缺少与 %s { 配对的 '}'" % kind)
            if tok[0:2] == ("PUNCT", "}"):
                self.advance()
                return node
            if tok[0] != "WORD":
                self.error("此处应为字段名，实际遇到 %r" % (tok[1],))
            key = tok[1]
            self.advance()
            node.fields.append((key, self.parse_value(key)))

    def parse_value(self, key):
        tok = self.peek()
        kind, value = tok[0], tok[1]
        if kind == "NL":
            nxt = self.peek_after_newlines()
            if nxt[0:2] == ("PUNCT", "{"):
                self.skip_newlines()
                self.advance()
                return self.parse_body(key)
            return ""
        if kind == "PUNCT" and value == "{":
            self.advance()
            return self.parse_body(key)
        if kind == "PUNCT" and value == "[":
            self.advance()
            return self.parse_array(key)
        if kind in ("STR", "NUM"):
            self.advance()
            return value
        if kind == "WORD":
            self.advance()
            return value
        if kind == "PUNCT" and value == "}":
            return ""
        self.error("字段 %s 的值不合法：%r" % (key, value))

    def parse_array(self, key):
        rows = [[]]
        while True:
            tok = self.peek()
            kind, value = tok[0], tok[1]
            if kind == "EOF":
                self.error("数组 [ 缺少配对的 ']'")
            if kind == "NL":
                self.advance()
                continue
            if kind == "PUNCT" and value == "]":
                self.advance()
                break
            if kind == "PUNCT" and value == ";":
                self.advance()
                rows.append([])
                continue
            if kind == "PUNCT" and value == ",":
                self.advance()
                continue
            if kind in ("STR", "NUM", "WORD"):
                rows[-1].append(value)
                self.advance()
                continue
            self.error("字段 %s 的数组中出现非法符号 %r" % (key, value))
        if len(rows) > 1 and not rows[-1]:
            rows.pop()  # 容忍末尾多余的分号
        return rows[0] if len(rows) == 1 else rows


def parse_mdl(text):
    """把 .mdl 文本解析为根节点（kind == "Model"）。"""
    if not isinstance(text, str):
        raise ParseError("模型内容必须是字符串")
    return _Parser(text).parse_document()
