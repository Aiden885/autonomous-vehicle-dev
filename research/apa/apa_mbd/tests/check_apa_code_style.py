#!/usr/bin/env python3
"""Check the APA PDF style rules locally, without compiling or invoking GAASD.

This lexical check inspects written declarations, not macro expansions or
preprocessor configurations. It is not a general-purpose C++ parser.
"""

import argparse
from pathlib import Path
import re
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from apa_scan import APA_CHILDREN, component_paths, expected_layout


HEADERS = {".h", ".hh", ".hpp", ".hxx"}
SOURCES = {".c", ".cc", ".cpp", ".cxx"}
IDENT = re.compile(r"[A-Za-z_]\w*")
TOKEN = re.compile(r"""
    (?P<directive>^[ \t]*\#(?:\\\n|[^\n])*)
  | (?P<comment>//(?:\\\n|[^\n])*|/\*.*?\*/)
  | (?P<literal>(?:u8|[uUL])?R"(?P<delimiter>[^()\s\\]{0,16})\(.*?\)(?P=delimiter)"
                |"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')
  | (?P<code>[A-Za-z_]\w*|\d[\w']*|::|->|[^\s])
""", re.VERBOSE | re.S | re.M)
TAG = re.compile(r"[@\\]tag_level(\d+)\b")
DOC_TAG = re.compile(r"^[ \t]*\*[ \t]+@(\w+)[ \t]+([^\n]+?)\s*$", re.M)
PAIRS = {"(": ")", "[": "]", "{": "}"}
RECORDS = {"struct", "class", "union", "enum"}
ACCESS = {"public", "protected", "private"}
NON_FIELDS = {"using", "typedef", "static_assert", "friend", "template"}
NON_NAMES = {"alignas", "decltype", "noexcept", "requires", "sizeof", "static_assert"}
SYNC_TAGS = ("cn_name", "type", "tag_level0", "tag_level1", "tag_level2", "version")
TAG_SUFFIXES = {"tag_level0": "库", "tag_level1": "包", "tag_level2": "组"}
MAX_COMPONENT_RUN_LINES = 120


def pair_delimiters(tokens):
    """Index matching delimiters so scopes can skip bodies and initializers."""
    stack, pairs = [], {}
    for index, token in enumerate(tokens):
        word = token[0]
        if word in PAIRS:
            stack.append(index)
        elif word in PAIRS.values():
            if not stack or PAIRS[tokens[stack[-1]][0]] != word:
                raise ValueError(f"unmatched {word!r}")
            pairs[stack.pop()] = index
    if stack:
        raise ValueError(f"unclosed {tokens[stack[-1]][0]!r}")
    return pairs


def function_name(words):
    """Recognize ordinary function declarators in a flat declaration prefix."""
    if not words or words[0] in {"using", "typedef", "static_assert"}:
        return None
    for index, word in enumerate(words):
        if word in {"=", "{", "["} and "operator" not in words[:index]:
            return None  # A variable initializer, array or lambda, not a function.
        if word != "(" or index == 0:
            continue
        name = index - 1
        if "operator" in words[:index]:
            name = words.index("operator")
            suffix = "".join(words[name:index])
        elif IDENT.fullmatch(words[name]) and words[name] not in NON_NAMES:
            if name and words[name - 1] == "~":
                name -= 1
            suffix = "".join(words[name:index])
        else:
            continue
        while name >= 2 and words[name - 1] == "::" and IDENT.fullmatch(words[name - 2]):
            suffix = words[name - 2] + "::" + suffix
            name -= 2
        return suffix
    return None


def declarations(tokens, pairs, start, end, scope="namespace"):
    """Yield (kind, name, offset, body_bounds) for function defs and struct fields."""
    words = []
    while start < end:
        word, offset = tokens[start]
        after = pairs[start] + 1 if word in PAIRS else start + 1
        if word == "[" and start + 1 < end and tokens[start + 1][0] == "[":
            start = after  # C++ attribute.
            continue
        if word == "(" and start + 1 < end and tokens[start + 1][0] in {"*", "&", "&&"}:
            word = "pointer"  # A parenthesized function pointer declarator.
        if word == "{":
            name = function_name(words)
            record = next((item for item in words if item in RECORDS), None)
            if words[:1] == ["namespace"] or words[:2] in (["inline", "namespace"], ["extern", "literal"]):
                yield from declarations(tokens, pairs, start + 1, after - 1, "namespace")
                words.clear()
            elif name:
                yield "function", name, offset, (start, after - 1)
                words.clear()
            elif record and "=" not in words:
                if record != "enum":
                    yield from declarations(tokens, pairs, start + 1, after - 1, record)
                # Keep the record statement so a field after its closing brace is checked.
                words.append(word)
            else:
                words.append(word)
        elif word == ";":
            name = function_name(words)
            if name and words[-2:] in (["=", "default"], ["=", "delete"]):
                yield "defaulted_function", name, offset, None
            elif scope in {"struct", "union"} and words and not name and words[0] not in NON_FIELDS:
                record_only = words[0] in RECORDS and (
                    words[-1] == "{" or len(words) <= (3 if words[:2] == ["enum", "class"] else 2))
                if not record_only:
                    yield "field", None, offset, None
            words.clear()
        elif word == ":" and len(words) == 1 and words[0] in ACCESS:
            words.clear()
        else:
            words.append(word)
        start = after


def check_component_class_body(path, root, class_name):
    where = str(path.relative_to(root))
    text = path.read_text(encoding="utf-8")
    tokens = [( "literal" if t.lastgroup == "literal" else t[0], t.start())
              for t in TOKEN.finditer(text) if t.lastgroup not in {"comment", "directive"}]
    try:
        pairs = pair_delimiters(tokens)
    except ValueError:
        return
    for idx, (word, _) in enumerate(tokens):
        if word != "class" or idx + 1 >= len(tokens) or tokens[idx + 1][0] != class_name:
            continue
        brace = next((j for j in range(idx + 2, len(tokens)) if tokens[j][0] in {"{", ";"}), None)
        if brace is None or tokens[brace][0] != "{":
            continue
        pos, end = brace + 1, pairs[brace]
        stmt = []
        while pos < end:
            tok, offset = tokens[pos]
            after = pairs[pos] + 1 if tok in PAIRS else pos + 1
            if tok == ":" and len(stmt) == 1 and stmt[0][0] in ACCESS:
                if stmt[0][0] != "public":
                    line_no = text.count("\n", 0, stmt[0][1]) + 1
                    yield f"{where}:{line_no}: disallowed {stmt[0][0]} section in class {class_name}"
                stmt.clear()
            elif tok in {";", "{"}:
                words = [w for w, _ in stmt]
                line_no = text.count("\n", 0, stmt[0][1] if stmt else offset) + 1
                is_using = words == ["using", "FuncModule", "::", "FuncModule"] and tok == ";"
                is_run = (tok == ";" and len(words) == 4 and words[:2] == ["void", "run"]
                          and words[2] == "(" and words[3] == "override")
                if not (is_using or is_run):
                    yield (f"{where}:{line_no}: unexpected member in class {class_name}; "
                           f"only using FuncModule::FuncModule and run() declaration allowed")
                stmt.clear()
            else:
                stmt.append((tok, offset))
            pos = after


def read_doc_tags(text):
    return dict(DOC_TAG.findall(text))


def check_file(path, root, run_owner=None, is_lib_header=False, expect_component=False):
    where = str(path.relative_to(root))
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as exc:
        yield f"{where}: cannot read file: {exc}"
        return

    def line(offset):
        return text.count("\n", 0, offset) + 1

    tokens = []
    for token in TOKEN.finditer(text):
        if token.lastgroup == "comment":
            for match in TAG.finditer(token[0]):
                if match[1] not in {"0", "1", "2"}:
                    yield f"{where}:{line(token.start() + match.start())}: unexpected {match[0]}"
        elif token.lastgroup != "directive":
            value = "literal" if token.lastgroup == "literal" else token[0]
            if is_lib_header and value == "inline":
                yield f"{where}:{line(token.start())}: inline is disallowed in lib/include headers"
            tokens.append((value, token.start()))

    if run_owner and not re.search(rf'^\s*#include\s+"{re.escape(run_owner)}\.hpp"', text, re.M):
        yield f"{where}: missing direct #include \"{run_owner}.hpp\""

    if not run_owner and path.suffix not in HEADERS:
        return

    runs = 0
    try:
        for kind, name, at, bounds in declarations(tokens, pair_delimiters(tokens), 0, len(tokens)):
            if run_owner and kind in {"function", "defaulted_function"}:
                if kind == "function" and name in {f"{run_owner}::run", f"apa::{run_owner}::run"}:
                    runs += 1
                    body_start, body_end = bounds
                    effective_lines = len({line(tokens[idx][1]) for idx in range(body_start + 1, body_end)})
                    if expect_component and effective_lines > MAX_COMPONENT_RUN_LINES:
                        yield (f"{where}:{line(at)}: component run() has {effective_lines} effective lines "
                               f"(limit {MAX_COMPONENT_RUN_LINES})")
                else:
                    yield f"{where}:{line(at)}: unexpected function definition {name}; only {run_owner}::run allowed"
            elif is_lib_header and kind == "function":
                yield f"{where}:{line(at)}: unexpected function body {name} in lib/include header"
            elif not run_owner and kind == "field":
                end = text.find("\n", at)
                tail = text[at + 1:len(text) if end == -1 else end]
                if not re.match(r"[ \t]*///<\s*\S", tail):
                    yield f"{where}:{line(at)}: expected trailing ///< with a field description"
    except ValueError as exc:
        yield f"{where}: cannot check declarations: {exc}"
        return
    if run_owner and runs != 1:
        yield f"{where}: expected exactly one {run_owner}::run definition, found {runs}"


def check_component(root, name):
    component = root / name
    paths = component_paths(name, "apa")
    for directory in ("include", "src"):
        for layer in ("mbd", "func"):
            required = component / directory / layer
            if not required.is_dir():
                yield f"{required.relative_to(root)}: missing required directory"
        func_dir = component / directory / "func"
        if func_dir.is_dir():
            for entry in sorted(func_dir.rglob("*")):
                yield f"{entry.relative_to(root)}: func directory must stay empty"
    for path in paths.values():
        if not (component / path).is_file():
            yield f"{name}/{path}: missing component file"

    expect_component = name in APA_CHILDREN
    expected_type = "component" if expect_component else "element"
    header = component / paths["header_path"]
    source = component / paths["source_path"]
    if header.is_file() and source.is_file():
        htags = read_doc_tags(header.read_text(encoding="utf-8"))
        stags = read_doc_tags(source.read_text(encoding="utf-8"))
        for tag in SYNC_TAGS:
            if not htags.get(tag):
                yield f"{name}/{paths['header_path']}: missing @{tag}"
            if not stags.get(tag):
                yield f"{name}/{paths['source_path']}: missing @{tag}"
            if htags.get(tag) and stags.get(tag) and htags[tag] != stags[tag]:
                yield (f"{name}: @{tag} mismatch between header ({htags[tag]!r}) "
                       f"and source ({stags[tag]!r})")
        for label, tags, rel in (("header", htags, paths["header_path"]),
                                 ("source", stags, paths["source_path"])):
            actual_type = tags.get("type")
            if actual_type and actual_type != expected_type:
                yield f"{name}/{rel}: expected @type {expected_type} in {label}, found {actual_type!r}"
            for tag, suffix in TAG_SUFFIXES.items():
                value = tags.get(tag)
                if value and not value.endswith(suffix):
                    yield f"{name}/{rel}: @{tag} ({value!r}) must end with {suffix!r}"
        yield from check_component_class_body(header, root, name)

    for directory in ("include", "src"):
        for path in sorted((component / directory).rglob("*")):
            if not path.is_file() or path.suffix not in HEADERS | SOURCES:
                continue
            relative = path.relative_to(component)
            if relative.as_posix() not in paths.values():
                if relative.parts[1] != "func":
                    yield f"{name}/{relative}: unexpected file outside {directory}/mbd"
                continue
            owner = name if relative.as_posix() == paths["source_path"] else None
            yield from check_file(path, root, run_owner=owner, expect_component=expect_component)


def check_lib_headers(root):
    lib_include = root / "lib" / "include"
    if not lib_include.is_dir():
        return
    for path in sorted(lib_include.glob("*.hpp")):
        if path.name == "FuncModule.hpp":
            continue
        yield from check_file(path, root, is_lib_header=True)


def main():
    names = sorted(expected_layout())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--component", choices=names, action="append",
                        help="check selected components only (default: all 28)")
    args = parser.parse_args()
    root = args.root.resolve()
    selected = args.component or names
    errors = [error for name in selected for error in check_component(root, name)]
    if not args.component or (root / "lib" / "include").is_dir():
        errors.extend(check_lib_headers(root))
    for error in errors:
        print(error)
    print(f"APA code style: components={len(selected)} errors={len(errors)}")
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
