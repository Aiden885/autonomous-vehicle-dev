"""Read the local FuncModule declaration and model-expression subsets, not arbitrary C++."""

from dataclasses import dataclass
import json
import math
import re


GROUPS = ("Input", "Output", "Param", "State", "Sub")
IDENT = r"[A-Za-z_]\w*"
NAME = rf"{IDENT}(?:::{IDENT})*"
TYPE = rf"(?:std::array\s*<\s*{NAME}\s*,\s*\d+\s*>|{NAME})"
DECL = re.compile(rf"({TYPE})\s+({IDENT})\s*(?:(=\s*[^;]+|\{{[^;]*\}})\s*)?;")
STRUCT = re.compile(rf"struct\s+({IDENT})\s*\{{")
NUMBER = r"(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?[uU]?"
UNIT = re.compile(r"\((m(?:/s(?:\^2)?|\^2)?|1/m|rad(?:/s)?|s|deg|Hz|%)\)")


def type_name(value):
    return re.sub(r"\s+", "", value)


def literal(value):
    if value in ("true", "false"):
        return value == "true"
    if re.fullmatch(rf"[-+]?{NUMBER}", value):
        value = value.rstrip("uU")
        if re.fullmatch(r"[-+]?\d+", value):
            return int(value)
        number = float(value)
        if math.isfinite(number):
            return number
    raise ValueError(f"unsupported scalar literal {value!r}")


@dataclass(frozen=True)
class Field:
    type: str
    name: str
    initializer: str
    description: str

    def spec(self):
        unit = UNIT.search(self.description)
        field = {"name": self.name, "type": self.type,
                 "unit": unit[1] if unit else "-", "description": self.description}
        if self.initializer.startswith("="):
            expr = self.initializer[1:].strip()
            try:
                field["default"] = literal(expr)
            except ValueError:
                field["cpp_initializer"] = self.initializer
        elif self.initializer:
            field["cpp_initializer"] = self.initializer
        return field


def declaration(text, description="", scope=""):
    match = DECL.fullmatch(text.strip())
    if not match:
        raise ValueError(f"unsupported field declaration {text.strip()!r}")
    kind, name, initializer = match.groups()
    kind = type_name(kind)
    if scope and kind in GROUPS:
        kind = f"{scope}::{kind}"
    return Field(kind, name, initializer or "", description)


def code_only(text):
    # Keep character offsets so field comments can be recovered from the original text.
    return re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'',
                  lambda m: re.sub(r"[^\n]", " ", m[0]), text, flags=re.S)


def closing_brace(code, start):
    depth = 0
    for part in re.finditer(r"[{}]", code[start:]):
        depth += 1 if part[0] == "{" else -1
        if depth == 0:
            return start + part.start()
    raise ValueError("unclosed brace")


def entries(code, start, end):
    """Yield direct declarations, named nested structs, or unsupported inline bodies."""
    while code[start:end].strip():
        token = re.search(r"[;{]", code[start:end])
        if token is None:
            raise ValueError(f"unterminated declaration {code[start:end].strip()!r}")
        at = start + token.start()
        if token[0] == ";":
            yield start, at, None, None
            start = at + 1
            continue
        close = closing_brace(code, at)
        prefix = code[start:at].strip()
        nested = re.fullmatch(rf"struct\s+({IDENT})", prefix)
        if "(" in prefix and ("=" not in prefix or "operator" in prefix) and not nested:
            yield start, close, None, close
            start = close + 1
            continue
        semi = code.index(";", close + 1, end)
        yield start, semi, nested[1] if nested else None, (at, close) if nested else None
        start = semi + 1


def put(fields, field):
    if field.name in fields:
        raise ValueError(f"duplicate field {field.name!r}")
    fields[field.name] = field


def fields_in(text, code, start, end, scope, types, trait_scope=""):
    fields = {}
    for first, last, nested, bounds in entries(code, start, end):
        if nested:
            qualified = f"{scope}::{nested}"
            opening, closing = bounds
            types[qualified] = fields_in(text, code, opening + 1, closing, qualified, types, trait_scope)
            tail = code[closing + 1:last].strip()
            if tail:
                member = declaration(f"{qualified} {tail};")
                put(fields, member)
        elif bounds is None:
            newline = text.find("\n", last + 1)
            tail = text[last + 1:newline if newline != -1 else len(text)]
            description = tail.partition("///<")[2].strip()
            field = declaration(code[first:last + 1], description, trait_scope)
            # C++ lookup can see members and siblings of the containing struct.
            array = re.fullmatch(r"std::array<(.+),(\d+)>", field.type)
            item = array[1] if array else field.type
            chain = scope.split("::")
            while chain:
                candidate = "::".join([*chain, item])
                if candidate in types:
                    kind = f"std::array<{candidate},{array[2]}>" if array else candidate
                    field = Field(kind, field.name, field.initializer, field.description)
                    break
                chain.pop()
            put(fields, field)
        elif trait_scope:
            raise ValueError("unsupported inline body in Traits field group")
    return fields


@dataclass
class Component:
    name: str
    groups: dict
    tags: dict
    includes: set
    nested_types: dict

    @property
    def is_block(self):
        return self.tags["type"] in {"block", "component"}


def read_component(path):
    name, text = path.stem, path.read_text(encoding="utf-8")
    code = code_only(text)
    scope = name + "Traits"
    match = re.search(rf"\bstruct\s+{scope}\s*\{{", code)
    if match is None:
        raise ValueError(f"missing struct {scope}")
    groups, nested_types = {}, {}
    for _, _, group, bounds in entries(code, match.end(), closing_brace(code, match.end() - 1)):
        if group not in GROUPS or group in groups:
            raise ValueError(f"unexpected or duplicate Traits group {group!r}")
        start, end = bounds
        groups[group] = fields_in(text, code, start + 1, end, f"{scope}::{group}", nested_types, scope)
    if set(groups) != set(GROUPS):
        raise ValueError(f"missing Traits groups: {', '.join(sorted(set(GROUPS) - groups.keys()))}")
    tags = dict(re.findall(r"^[ \t]*\*[ \t]+@(\w+)[ \t]+([^\n]+?)\s*$", text, flags=re.M))
    for tag in ("cn_name", "type", "version"):
        if not tags.get(tag):
            raise ValueError(f"missing @{tag}")
    if tags["type"] not in {"block", "component", "atomic", "element"}:
        raise ValueError(f"unsupported @type {tags['type']!r}")
    includes = set(re.findall(r'^\s*#include\s+"([^"]+)"', text, flags=re.M))
    return Component(name, groups, tags, includes, nested_types)


def read_payloads(path, types, symbols):
    text = path.read_text(encoding="utf-8")
    code, pos = code_only(text), 0
    while match := STRUCT.search(code, pos):
        end = closing_brace(code, match.end() - 1)
        types[match[1]] = fields_in(text, code, match.end(), end, match[1], types)
        pos = end + 1
    for kind, body in re.findall(rf"\benum\s+class\s+({IDENT})\s*\{{([^{{}}]*)\}}", code):
        for entry in body.split(","):
            if entry.strip():
                name = entry.partition("=")[0].strip()
                if not re.fullmatch(IDENT, name):
                    raise ValueError(f"unsupported enum member {entry.strip()!r}")
                symbols[f"{kind}::{name}"] = kind


def json_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def read_json(path):
    def bad_constant(token):
        raise ValueError(f"invalid JSON constant {token}")

    value = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=json_object,
                       parse_constant=bad_constant)
    if not isinstance(value, dict):
        raise ValueError("expected a JSON object")
    return value


TOKEN = re.compile(rf"{NUMBER}|{IDENT}|::|\|\||&&|==|!=|<=|>=|[.()?:!+*/%<>\[\]{{}},=-]")
PRECEDENCE = {op: level for level, ops in enumerate(
    ("||", "&&", "== !=", "< <= > >=", "+ -", "* / %"), 1) for op in ops.split()}
NUMERIC = {"Real", "Integer", "UInteger", "std::uint64_t"}
BUILTIN_FUNCTIONS = {
    "std::fabs": ("Real", "Real"),
    "std::isfinite": ("Real", "Boolean"),
}


def check_type(expected, actual):
    if actual == expected:
        return
    if actual == "int literal" and expected in NUMERIC:
        return
    if actual == "real literal" and expected == "Real":
        return
    raise ValueError(f"expected {expected}, got {actual if not actual.endswith(' literal') else actual.split()[0]}")


def merge_numeric(left, right):
    if any(kind not in NUMERIC | {"int literal", "real literal"} for kind in (left, right)):
        raise ValueError(f"numeric operands required, got {left} and {right}")
    if left == right:
        return left
    if "Real" in (left, right) or "real literal" in (left, right):
        return "Real"
    if "int literal" in (left, right):
        return right if left == "int literal" else left
    raise ValueError(f"mixed integral types not supported: {left} and {right}")


class Expression:
    def __init__(self, text, resolve, types):
        if not isinstance(text, str) or not text.strip():
            raise ValueError("expected a nonempty expression string")
        self.tokens = []
        pos = 0
        for match in TOKEN.finditer(text):
            if text[pos:match.start()].strip():
                raise ValueError(f"unsupported expression syntax near {text[pos:]!r}")
            self.tokens.append(match[0])
            pos = match.end()
        if text[pos:].strip():
            raise ValueError(f"unsupported expression syntax near {text[pos:]!r}")
        self.tokens.append("")
        self.index = 0
        self.resolve = resolve
        self.types = types

    def peek(self):
        return self.tokens[self.index]

    def take(self, expected=None):
        token = self.peek()
        if not token or (expected is not None and token != expected):
            raise ValueError(f"expected {expected or 'operand'}, got {token or 'end of expression'}")
        self.index += 1
        return token

    def aggregate(self, kind):
        fields = self.types.get(kind)
        if fields is None:
            raise ValueError(f"unknown aggregate type {kind!r}")
        order = {name: i for i, name in enumerate(fields)}
        previous = -1
        self.take("{")
        while self.peek() != "}":
            self.take(".")
            name = self.take()
            if name not in fields:
                raise ValueError(f"unknown field {name!r} in {kind}")
            if order[name] <= previous:
                raise ValueError(f"duplicate or out-of-order designator {name!r} in {kind}")
            previous = order[name]
            self.take("=")
            check_type(fields[name].type, self.expr())
            if self.peek() != ",":
                break
            self.take(",")
        self.take("}")
        return kind

    def term(self):
        token = self.take()
        if token in {"!", "+", "-"}:
            result = self.term()
            if token == "!":
                check_type("Boolean", result)
                return "Boolean"
            return merge_numeric(result, result)
        if token == "(":
            result = self.expr()
            self.take(")")
        elif token in {"true", "false"}:
            result = "Boolean"
        elif re.fullmatch(NUMBER, token):
            number = literal(token)
            result = "int literal" if isinstance(number, int) else "real literal"
        elif re.fullmatch(IDENT, token):
            while self.peek() == "::":
                self.take("::")
                token += "::" + self.take()
            if token in BUILTIN_FUNCTIONS and self.peek() == "(":
                arg_type, ret_type = BUILTIN_FUNCTIONS[token]
                self.take("(")
                check_type(arg_type, self.expr())
                self.take(")")
                result = ret_type
            else:
                result = self.aggregate(token) if self.peek() == "{" else self.resolve(token)
        else:
            raise ValueError(f"unsupported operand {token!r}")
        while self.peek() in {".", "["}:
            if self.take() == ".":
                member = self.take()
                field = self.types.get(result, {}).get(member) if isinstance(result, str) else result.get(member)
                if field is None:
                    raise ValueError(f"unknown field {member!r}")
                result = field.type
            else:
                array = re.fullmatch(r"std::array<(.+),(\d+)>", result) if isinstance(result, str) else None
                if array is None:
                    raise ValueError("subscript requires a fixed array")
                index = self.take()
                if not index.isdecimal() or int(index) >= int(array[2]):
                    raise ValueError(f"expected literal array index in [0, {int(array[2]) - 1}]")
                self.take("]")
                result = array[1]
        if not isinstance(result, str):
            raise ValueError(f"source {token!r} requires a field")
        return result

    def expr(self, minimum=0):
        left = self.term()
        while (level := PRECEDENCE.get(self.peek(), -1)) >= minimum:
            op = self.take()
            right = self.expr(level + 1)
            if op in {"&&", "||"}:
                check_type("Boolean", left)
                check_type("Boolean", right)
                left = "Boolean"
            elif op in {"==", "!="} and left == right and left not in self.types and "[" not in left and not left.startswith("std::array<"):
                left = "Boolean"
            else:
                left = merge_numeric(left, right)
                if op == "%" and left in {"Real", "real literal"}:
                    raise ValueError("remainder requires integral operands")
                if op in {"==", "!=", "<", "<=", ">", ">="}:
                    left = "Boolean"
        if minimum == 0 and self.peek() == "?":
            self.take("?")
            check_type("Boolean", left)
            left = self.expr()
            self.take(":")
            right = self.expr()
            left = left if left == right else merge_numeric(left, right)
        return left

    def infer(self):
        result = self.expr()
        if self.peek():
            raise ValueError(f"unsupported expression syntax near {self.peek()!r}")
        return result
