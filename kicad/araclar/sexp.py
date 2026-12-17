"""Minimal KiCad S-expression reader/writer used by the conversion scripts."""
import re

_TOKEN = re.compile(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()]+')


class Sym(str):
    """Bare (unquoted) atom."""


def parse(text):
    stack, cur = [], []
    for m in _TOKEN.finditer(text):
        t = m.group(0)
        if t == "(":
            stack.append(cur)
            cur = []
        elif t == ")":
            done = cur
            cur = stack.pop()
            cur.append(done)
        elif t.startswith('"'):
            cur.append(t[1:-1].replace('\\"', '"').replace("\\\\", "\\"))
        else:
            cur.append(Sym(t))
    return cur[0]


def dump(node, indent=0):
    if not isinstance(node, list):
        if isinstance(node, Sym):
            return str(node)
        return '"' + str(node).replace("\\", "\\\\").replace('"', '\\"') + '"'
    if not node:
        return "()"
    simple = all(not isinstance(x, list) for x in node)
    if simple:
        return "(" + " ".join(dump(x) for x in node) + ")"
    pad = "\t" * (indent + 1)
    parts = ["(" + dump(node[0])]
    for x in node[1:]:
        if isinstance(x, list):
            parts.append("\n" + pad + dump(x, indent + 1))
        else:
            parts.append(" " + dump(x))
    return "".join(parts) + "\n" + "\t" * indent + ")"


def head(n):
    return n[0] if isinstance(n, list) and n else None


def find(n, name):
    return [x for x in n if isinstance(x, list) and x and x[0] == name]


def first(n, name):
    r = find(n, name)
    return r[0] if r else None


def prop(n, key):
    for p in find(n, "property"):
        if p[1] == key:
            return p[2]
    return None
