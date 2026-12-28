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
from apa_scan import APA_CHILDREN, APA_PRIMITIVE_COMPONENTS, component_paths, expected_layout
from apa_scan_contract import read_component


HEADERS = {".h", ".hh", ".hpp", ".hxx"}
SOURCES = {".c", ".cc", ".cpp", ".cxx"}
IDENT = re.compile(r"[A-Za-z_]\w*")
TOKEN = re.compile(r"""
    (?P<directive>^[ \t]*\#(?:\\\n|[^\n])*)
  | (?P<comment>//(?:\\\n|[^\n])*|/\*.*?\*/)
  | (?P<literal>(?:u8|[uUL])?R"(?P<delimiter>[^()\s\\]{0,16})\(.*?\)(?P=delimiter)"
                |"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')
  | (?P<code>[A-Za-z_]\w*|\d[\w']*|::|->|&&|\|\||==|!=|<=|>=|[^\s])
""", re.VERBOSE | re.S | re.M)
TAG = re.compile(r"[@\\]tag_level(\d+)\b")
DOC_TAG = re.compile(r"^[ \t]*\*[ \t]+@(\w+)[ \t]+([^\n]+?)\s*$", re.M)
PAIRS = {"(": ")", "[": "]", "{": "}"}
RECORDS = {"struct", "class", "union", "enum"}
ACCESS = {"public", "protected", "private"}
NON_FIELDS = {"using", "typedef", "static_assert", "friend", "template"}
NON_NAMES = {"alignas", "decltype", "noexcept", "requires", "sizeof", "static_assert"}
CONTROL_KEYWORDS = {
    "if", "else", "for", "while", "switch", "return", "catch", "throw",
    "sizeof", "alignof", "decltype", "noexcept", "static_cast",
    "const_cast", "reinterpret_cast", "dynamic_cast",
}
SYNC_TAGS = ("cn_name", "type", "tag_level0", "tag_level1", "tag_level2", "version")
TAG_SUFFIXES = {"tag_level0": "库", "tag_level1": "包", "tag_level2": "组"}
MAX_COMPONENT_RUN_LINES = 120
COMPONENT_RUN_LINE_LIMITS = {"ApaPlanning": 100}
TRAITS_SUBSTRUCTS = {"Input", "Output", "Param", "State", "Sub"}
ALLOWED_COMPONENT_LOCAL_SCALARS = {
    "Boolean", "Integer", "UInteger", "Real",
    "bool", "char", "int", "long", "short", "unsigned", "signed", "double", "float",
    "size_t", "uint64_t", "int32_t", "uint32_t",
}
COMPOSITE_LOCAL_DECL = re.compile(
    r"(?:(?:const|volatile|constexpr) )*"
    r"(?P<type>(?:[A-Za-z_]\w* :: )*[A-Za-z_]\w*(?: < .+ >)?)"
    r"(?P<indirect>(?: (?:const|volatile|\*|&|&&))*) "
    r"(?P<name>[A-Za-z_]\w*)(?P<array> \[.*\])?"
)
LOGICAL_COMPARE_OPS = {"&&", "||", "!", "==", "!=", "<", "<=", ">", ">="}
ARRAY_METHODS = {
    "at", "back", "begin", "cbegin", "cend", "crbegin", "crend", "data",
    "empty", "end", "fill", "front", "max_size", "rbegin", "rend", "size", "swap",
}
ARRAY_DECLARATOR = re.compile(
    rf"\bstd :: array < [^>]+ > (?:(?:const|volatile|&|\*) )*({IDENT.pattern})\b")
AUTO_ALIAS = re.compile(
    rf"\bauto &? *({IDENT.pattern}) = ((?:{IDENT.pattern} (?:\.|->) )*{IDENT.pattern}) ;")


def array_member_calls(body, array_fields):
    """Check explicit std::array declarations and simple aliases, not arbitrary C++ types."""
    words = [token[0] for token in body]
    code = " ".join(words)
    locals_ = set(ARRAY_DECLARATOR.findall(code))
    for alias, target in AUTO_ALIAS.findall(code):
        parts = target.split()
        known = locals_ if len(parts) == 1 else array_fields
        if parts[-1] in known:
            locals_.add(alias)
    for idx in range(2, len(words) - 1):
        receiver, connector, method, opening = words[idx - 2:idx + 2]
        if connector not in {".", "->"} or opening != "(" or method not in ARRAY_METHODS:
            continue
        known = array_fields if idx >= 3 and words[idx - 3] in {".", "->"} else locals_
        if receiver in known:
            yield body[idx][1], f"{receiver}{connector}{method}"


def collect_array_fields(root):
    fields = set()
    for path in (*root.glob("*/include/mbd/*.hpp"),
                 *root.glob("common/include/*.hpp"),
                 *root.glob("lib/include/*.hpp")):
        code = " ".join(t[0] for t in TOKEN.finditer(path.read_text(encoding="utf-8"))
                        if t.lastgroup == "code")
        fields.update(ARRAY_DECLARATOR.findall(code))
    return fields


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


def check_component_class_body(path, root, class_name, expect_component):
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
        constructors = 0
        while pos < end:
            tok, offset = tokens[pos]
            after = pairs[pos] + 1 if tok in PAIRS else pos + 1
            if expect_component and not stmt and tok == class_name and pos + 1 < end:
                signature = ("( Param param = Param { } , State state = State { } ) "
                             ": FuncModule { Sub {").split()
                start = pos + 1
                if [item[0] for item in tokens[start:start + len(signature)]] == signature:
                    init_start = start + len(signature) - 3
                    sub_end = pairs[init_start + 2]
                    init_end = pairs[init_start]
                    suffix = ", std :: move ( param ) , std :: move ( state )".split()
                    if ([item[0] for item in tokens[sub_end + 1:init_end]] == suffix
                            and [item[0] for item in tokens[init_end + 1:init_end + 3]] == ["{", "}"]):
                        constructors += 1
                        pos = init_end + 3
                        continue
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
                if not (is_run or (is_using and not expect_component)):
                    yield (f"{where}:{line_no}: unexpected member in class {class_name}; "
                           "only run() and the prescribed constructor form are allowed")
                stmt.clear()
            else:
                stmt.append((tok, offset))
            pos = after
        if expect_component and constructors != 1:
            yield f"{where}: CTOR-005: expected one explicit Sub/Param/State constructor"


def read_doc_tags(text):
    return dict(DOC_TAG.findall(text))


def check_header_pragma_once(path, root, text):
    where = str(path.relative_to(root))
    directives = [t for t in TOKEN.finditer(text) if t.lastgroup == "directive"]
    has_pragma = any(re.match(r"^[ \t]*#[ \t]*pragma[ \t]+once\b", d[0]) for d in directives)
    if not has_pragma:
        yield f"{where}: missing #pragma once header guard"
    for d in directives:
        if re.match(r"^[ \t]*#[ \t]*(?:ifndef|define|endif)\b", d[0]):
            line_no = text.count("\n", 0, d.start()) + 1
            yield f"{where}:{line_no}: macro include guard is disallowed; use #pragma once"


def check_component_traits_briefs(path, root, text, class_name):
    where = str(path.relative_to(root))
    traits_name = f"{class_name}Traits"
    for match in TOKEN.finditer(text):
        if match.lastgroup != "code" or match[0] != "struct":
            continue
        after = text[match.end():match.end() + 80]
        m = re.match(r"\s+([A-Za-z_]\w*)\s*\{", after)
        if not m:
            continue
        struct_name = m.group(1)
        if struct_name != traits_name and struct_name not in TRAITS_SUBSTRUCTS:
            continue
        # Inspect preceding comment block immediately before `struct ...`
        prefix = text[:match.start()].rstrip()
        if not prefix.endswith("*/"):
            line_no = text.count("\n", 0, match.start()) + 1
            yield f"{where}:{line_no}: CMT-009/010: missing /** @brief ... */ before struct {struct_name}"
            continue
        start_cmt = prefix.rfind("/**")
        if start_cmt < 0 or "@brief" not in prefix[start_cmt:]:
            line_no = text.count("\n", 0, match.start()) + 1
            yield f"{where}:{line_no}: CMT-009/010: missing @brief in comment before struct {struct_name}"


def check_composite_run_rules(where, text, tokens, pairs, body_start, body_end, sub_order):
    def line(offset):
        return text.count("\n", 0, offset) + 1

    # 1. CMT-026/035: non-empty composite run() must contain at least one /** @brief ... */ comment
    if body_end > body_start + 1:
        body_slice = text[tokens[body_start][1]:tokens[body_end][1]]
        if not re.search(r"/\*\*[\s\S]*?@brief\b[\s\S]*?\*/", body_slice):
            yield f"{where}:{line(tokens[body_start][1])}: CMT-026/035: composite run() requires /** @brief ... */ step comments"

    # The scanner loses member selection inside an execute branch.
    branch_member_offsets = set()
    for idx in range(body_start + 1, body_end):
        token = tokens[idx][0]
        if token not in {"if", "else"}:
            continue
        start = idx + 1
        if token == "if" and tokens[start][0] == "(":
            start = pairs[start] + 1
        if tokens[start][0] == "if":
            continue
        if tokens[start][0] == "{":
            end = pairs[start]
        else:
            end = next((pos for pos in range(start, body_end)
                        if tokens[pos][0] in {";", "}"}), body_end)
        for pos in range(start, end):
            op = tokens[pos][0]
            if op in {".", "->"} and IDENT.fullmatch(tokens[pos + 1][0]):
                branch_member_offsets.add(tokens[pos][1])
    for offset in sorted(branch_member_offsets):
        yield f"{where}:{line(offset)}: execute branch must not access structure members"

    # 2. Sub call order + BODY-025/026 + BODY-022 + BODY-031/033/041
    call_order = []
    # Collect statements at block level inside run()
    pos = body_start + 1
    stmt = []
    while pos < body_end:
        tok, offset = tokens[pos]
        if tok == "if":
            # Expect if ( <single_name> )
            if pos + 1 < body_end and tokens[pos + 1][0] == "(":
                cond_close = pairs[pos + 1]
                cond_toks = [tokens[k][0] for k in range(pos + 2, cond_close)]
                valid_ref = bool(cond_toks) and all(
                    (IDENT.fullmatch(t) if idx % 2 == 0 else t == ".")
                    for idx, t in enumerate(cond_toks)
                ) and (len(cond_toks) % 2 == 1)
                if not valid_ref:
                    yield (f"{where}:{line(tokens[pos][1])}: BODY-041: if() condition in composite run() "
                           "must be a single named variable")
                stmt.clear()
                pos = cond_close + 1
                continue
        if tok == "else":
            stmt.clear()
            pos += 1
            continue
        if tok == "{":
            if not stmt:
                pos += 1
                continue
            close_idx = pairs[pos]
            stmt.append((tok, offset))
            pos = close_idx + 1
            continue
        if tok == "}":
            stmt.clear()
            pos += 1
            continue
        if tok == ";":
            words = [w for w, _ in stmt]
            # Submodule run call check: sub_ . <inst> . run ( <arg1> , <arg2> )
            if (len(words) >= 9 and words[:2] == ["sub_", "."] and words[3:6] == [".", "run", "("]
                    and words[-1] == ")"):
                inst = words[2]
                call_order.append(inst)
                args_str = " ".join(words[6:-1])
                expected_args = f"{inst}_in , {inst}_out"
                if args_str != expected_args:
                    yield (f"{where}:{line(stmt[0][1])}: BODY-025/026: sub_.{inst}.run() must pass "
                           f"({inst}_in, {inst}_out)")
            # Chained logical/comparison operators check (allow at most 1 operator per statement)
            op_count = sum(1 for w in words if w in LOGICAL_COMPARE_OPS)
            if op_count > 1:
                yield (f"{where}:{line(stmt[0][1])}: BODY-031/033/041: split compound logical/comparison "
                       "expression into single-operator named variables")
            # BODY-022 check: variable declaration outside sub_.run / Traits::Input / Traits::Output
            prefix = []
            for word in words:
                if word in {"=", "{"}:
                    break
                prefix.append(word)
            declaration = COMPOSITE_LOCAL_DECL.fullmatch(" ".join(prefix))
            if declaration:
                type_name = declaration["type"].replace(" :: ", "::")
                variable = declaration["name"]
                indirect = declaration["indirect"] or declaration["array"]
                is_port = re.fullmatch(r"(?:apa::)?[A-Za-z_]\w*Traits::(?:Input|Output)", type_name)
                is_scalar = type_name.rsplit("::", 1)[-1] in ALLOWED_COMPONENT_LOCAL_SCALARS
                if indirect or not (is_port or is_scalar):
                    yield (f"{where}:{line(stmt[0][1])}: BODY-022: disallowed local struct/object "
                           f"{type_name} {variable} in composite run()")
            stmt.clear()
            pos += 1
            continue
        stmt.append((tok, offset))
        pos += 1

    if sub_order is not None and call_order != sub_order:
        yield (f"{where}: v3.9 Sub order mismatch: header Sub {sub_order!r} != run() call order {call_order!r}")


COMPOUND_ASSIGN_PREFIX = {"+", "-", "*", "/", "%", "&", "|", "^"}
RUN004_DISALLOWED_KEYWORDS = {"assert", "static_assert", "struct", "class", "enum", "union", "typedef"}


def extract_run_doxygen(text, sig_pattern):
    match = re.search(r"(/\*\*(?:(?!/\*\*).)*?\*/)\s*" + sig_pattern, text, re.S)
    if not match:
        return None
    return "\n".join(line.strip() for line in match.group(1).splitlines())


def check_output_readback(where, text, tokens, pairs, body_start, body_end):
    """BODY-010: output is write-only in run(); forbid readbacks, compound ops, and post-write uses."""
    def line(offset):
        return text.count("\n", 0, offset) + 1

    def check_no_output(seq, reason):
        for tok, offset in seq:
            if tok == "output":
                yield f"{where}:{line(offset)}: BODY-010: {reason}"

    written_fields = set()
    pos = body_start + 1
    stmt = []
    while pos < body_end:
        tok, offset = tokens[pos]
        if tok in {"if", "for", "while", "switch"} and pos + 1 < body_end and tokens[pos + 1][0] == "(":
            cond_close = pairs[pos + 1]
            yield from check_no_output(tokens[pos + 2:cond_close], f"output must not be read in {tok}() condition")
            stmt.clear()
            pos = cond_close + 1
            continue
        if tok == "else":
            stmt.clear()
            pos += 1
            continue
        if tok == "{" and not stmt:
            pos += 1
            continue
        if tok == "}":
            stmt.clear()
            pos += 1
            continue
        if tok == ";":
            words = [w for w, _ in stmt]
            # 1. Reject ++ / -- applied to any output chain
            for i, (w, off) in enumerate(stmt):
                if w == "output":
                    if i >= 2 and words[i - 1] == words[i - 2] and words[i - 1] in {"+", "-"}:
                        yield f"{where}:{line(off)}: BODY-010: increment/decrement on output is disallowed"
                    j = i + 1
                    while j < len(stmt) and words[j] in {".", "["}:
                        if words[j] == ".":
                            j += 2
                        else:
                            depth = 1
                            j += 1
                            while j < len(stmt) and depth > 0:
                                if words[j] == "[":
                                    depth += 1
                                elif words[j] == "]":
                                    depth -= 1
                                j += 1
                    if j + 1 < len(stmt) and words[j] == words[j + 1] and words[j] in {"+", "-"}:
                        yield f"{where}:{line(off)}: BODY-010: increment/decrement on output is disallowed"

            # 2. Check top-level '=' (depth 0 in parens/brackets/braces)
            eq_idx = None
            depth = 0
            for i, w in enumerate(words):
                if w in {"(", "[", "{"}:
                    depth += 1
                elif w in {")", "]", "}"}:
                    depth -= 1
                elif depth == 0 and w == "=":
                    eq_idx = i
                    break

            if eq_idx is not None:
                lhs = stmt[:eq_idx]
                rhs = stmt[eq_idx + 1:]
                lhs_words = [w for w, _ in lhs]
                is_compound = bool(lhs_words) and lhs_words[-1] in COMPOUND_ASSIGN_PREFIX
                if is_compound and any(w == "output" for w in lhs_words):
                    yield f"{where}:{line(stmt[0][1])}: BODY-010: compound assignment reads back output"
                elif lhs_words[:1] == ["output"]:
                    # Check LHS bracket expressions do not read output
                    b_depth = 0
                    for w, off in lhs[1:]:
                        if w == "[":
                            b_depth += 1
                        elif w == "]":
                            b_depth -= 1
                        elif b_depth > 0 and w == "output":
                            yield f"{where}:{line(off)}: BODY-010: output must not be read inside LHS index"
                    yield from check_no_output(rhs, "output must not be read back on RHS of assignment")
                    if len(lhs_words) >= 3 and lhs_words[1] == "." and IDENT.fullmatch(lhs_words[2]):
                        written_fields.add(lhs_words[2])
                else:
                    yield from check_no_output(rhs, "output must not be read back on RHS of assignment")
                    yield from check_no_output(lhs, "output must not be used on LHS of non-output assignment")
            else:
                # 3. Standalone call/expression: forbid passing already-written output fields
                for i, (w, off) in enumerate(stmt):
                    if w != "output":
                        continue
                    if i + 2 < len(stmt) and words[i + 1] == "." and IDENT.fullmatch(words[i + 2]):
                        field = words[i + 2]
                        if field in written_fields:
                            yield (f"{where}:{line(off)}: BODY-010: output.{field} must not be read "
                                   "after being written")
                    elif written_fields:
                        yield f"{where}:{line(off)}: BODY-010: output must not be read after being written"
            stmt.clear()
            pos += 1
            continue
        stmt.append((tok, offset))
        pos += 1


def check_run004_source(where, text, tokens):
    """RUN-004: forbid macros, assertions, and type definitions in module .cpp files."""
    def line(offset):
        return text.count("\n", 0, offset) + 1

    for directive in TOKEN.finditer(text):
        if directive.lastgroup == "directive" and re.match(r"^[ \t]*#[ \t]*(?:define|undef)\b", directive[0]):
            yield f"{where}:{line(directive.start())}: RUN-004: macro directive is disallowed in module .cpp"
    for idx, (tok, offset) in enumerate(tokens):
        if tok in RUN004_DISALLOWED_KEYWORDS:
            yield f"{where}:{line(offset)}: RUN-004: '{tok}' is disallowed in module .cpp"
        elif tok == "using" and idx + 2 < len(tokens) and IDENT.fullmatch(tokens[idx + 1][0]) and tokens[idx + 2][0] == "=":
            yield f"{where}:{line(offset)}: RUN-004: type alias 'using {tokens[idx + 1][0]} =' is disallowed in module .cpp"


def check_file(path, root, run_owner=None, is_lib_header=False, expect_component=False, array_fields=(),
               class_name=None, sub_order=None):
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

    if path.suffix in HEADERS:
        yield from check_header_pragma_once(path, root, text)
    if not run_owner and not is_lib_header and class_name:
        yield from check_component_traits_briefs(path, root, text, class_name)

    if run_owner:
        own_header = f'"{run_owner}.hpp"'
        includes = [t for t in TOKEN.finditer(text) if t.lastgroup == "directive"
                    and re.match(r"[ \t]*#[ \t]*include\b", t[0])]
        direct = [t for t in includes
                  if re.match(rf"[ \t]*#[ \t]*include\s+{re.escape(own_header)}", t[0])]
        if not direct:
            yield f"{where}: missing direct #include {own_header}"
        for include in includes:
            if include in direct:
                continue
            yield f"{where}:{line(include.start())}: INC-001/RUN-003: only direct #include {own_header} is allowed"
        yield from check_run004_source(where, text, tokens)

    if not run_owner and path.suffix not in HEADERS:
        return

    runs = 0
    try:
        pairs = pair_delimiters(tokens)
        for kind, name, at, bounds in declarations(tokens, pairs, 0, len(tokens)):
            if run_owner and kind in {"function", "defaulted_function"}:
                if kind == "function" and name in {f"{run_owner}::run", f"apa::{run_owner}::run"}:
                    runs += 1
                    body_start, body_end = bounds
                    yield from check_output_readback(where, text, tokens, pairs, body_start, body_end)
                    for offset, call in array_member_calls(tokens[body_start + 1:body_end], array_fields):
                        yield f"{where}:{line(offset)}: std::array member call {call!r} is disallowed; use indexing"
                    effective_lines = len({line(tokens[idx][1]) for idx in range(body_start + 1, body_end)})
                    line_limit = COMPONENT_RUN_LINE_LIMITS.get(run_owner, MAX_COMPONENT_RUN_LINES)
                    if expect_component and effective_lines > line_limit:
                        yield (f"{where}:{line(at)}: component run() has {effective_lines} effective lines "
                               f"(limit {line_limit})")
                    if expect_component:
                        yield from check_composite_run_rules(
                            where, text, tokens, pairs, body_start, body_end, sub_order)
                        for idx in range(body_start + 1, body_end):
                            if tokens[idx][0] == "return":
                                yield f"{where}:{line(tokens[idx][1])}: return is disallowed in component run()"
                            if tokens[idx][0] == "?":
                                yield (f"{where}:{line(tokens[idx][1])}: BODY-104: ternary operator "
                                       "is disallowed in component run(); use an explicit if/else merge")
                            if tokens[idx][0] != "(" or not IDENT.fullmatch(tokens[idx - 1][0]):
                                continue
                            word = tokens[idx - 1][0]
                            if word in CONTROL_KEYWORDS:
                                continue
                            is_sub_run = (
                                idx >= body_start + 6
                                and word == "run"
                                and tokens[idx - 2][0] == "."
                                and IDENT.fullmatch(tokens[idx - 3][0])
                                and tokens[idx - 4][0] == "."
                                and tokens[idx - 5][0] == "sub_"
                                and (idx == body_start + 6 or tokens[idx - 6][0] not in {".", "->", "::"})
                            )
                            is_std_call = (
                                idx >= body_start + 4
                                and tokens[idx - 2][0] == "::"
                                and tokens[idx - 3][0] == "std"
                                and (idx == body_start + 4 or tokens[idx - 4][0] not in {".", "->", "::"})
                            )
                            if not (is_sub_run or is_std_call):
                                pos = idx - 1
                                parts = [tokens[pos][0]]
                                while pos >= body_start + 3 and tokens[pos - 1][0] in {".", "->", "::"} and IDENT.fullmatch(tokens[pos - 2][0]):
                                    parts.append(tokens[pos - 1][0])
                                    parts.append(tokens[pos - 2][0])
                                    pos -= 2
                                callee = "".join(reversed(parts))
                                yield (f"{where}:{line(tokens[idx - 1][1])}: disallowed function call {callee!r} "
                                       f"in component run(); only sub_.<name>.run() and std:: calls are allowed")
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


def check_component(root, name, array_fields):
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

    expect_component = name in APA_CHILDREN or name in APA_PRIMITIVE_COMPONENTS
    expected_type = "component" if expect_component else "element"
    header = component / paths["header_path"]
    source = component / paths["source_path"]
    if header.is_file() and source.is_file():
        header_text = header.read_text(encoding="utf-8")
        source_text = source.read_text(encoding="utf-8")
        htags = read_doc_tags(header_text)
        stags = read_doc_tags(source_text)
        header_doc = extract_run_doxygen(header_text, r"void\s+run\s*\(")
        source_doc = extract_run_doxygen(source_text, rf"void\s+{re.escape(name)}::run\s*\(")
        if not header_doc or not source_doc:
            yield f"{name}: missing Doxygen comment block before run() in header or source"
        elif header_doc != source_doc:
            yield f"{name}: run() Doxygen comment differs between header and source (FuncModule v3.11)"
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
        yield from check_component_class_body(header, root, name, expect_component)

    for directory in ("include", "src"):
        for path in sorted((component / directory).rglob("*")):
            if not path.is_file() or path.suffix not in HEADERS | SOURCES:
                continue
            relative = path.relative_to(component)
            if relative.as_posix() not in paths.values():
                if relative.parts[1] != "func":
                    yield f"{name}/{relative}: unexpected file outside {directory}/mbd"
                continue
            sub_order = None
            if expect_component and header.is_file():
                try:
                    sub_order = list(read_component(header).groups["Sub"].keys())
                except ValueError:
                    sub_order = None
            owner = name if relative.as_posix() == paths["source_path"] else None
            yield from check_file(path, root, run_owner=owner, expect_component=expect_component,
                                  array_fields=array_fields, class_name=name, sub_order=sub_order)

    pdf_path = component / "doc" / "mbd" / f"{name}.pdf"
    if not pdf_path.is_file():
        yield f"{name}/doc/mbd/{name}.pdf: missing same-name design document PDF"
    else:
        try:
            if pdf_path.read_bytes()[:5] != b"%PDF-":
                yield f"{name}/doc/mbd/{name}.pdf: invalid PDF file header"
        except OSError as exc:
            yield f"{name}/doc/mbd/{name}.pdf: cannot read file: {exc}"


def check_lib_headers(root):
    for subdir in ("common", "lib"):
        lib_include = root / subdir / "include"
        if not lib_include.is_dir():
            continue
        for path in sorted(lib_include.glob("*.hpp")):
            if path.name == "FuncModule.hpp":
                try:
                    text = path.read_text(encoding="utf-8")
                except (OSError, UnicodeError) as exc:
                    yield f"{subdir}/include/FuncModule.hpp: cannot read file: {exc}"
                    continue
                yield from check_header_pragma_once(path, root, text)
                continue
            yield from check_file(path, root, is_lib_header=True)


def main():
    names = sorted(expected_layout())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--component", choices=names, action="append",
                        help="check selected components only (default: all)")
    args = parser.parse_args()
    root = args.root.resolve()
    selected = args.component or names
    array_fields = collect_array_fields(root)
    errors = [error for name in selected for error in check_component(root, name, array_fields)]
    if not args.component or (root / "common" / "include").is_dir() or (root / "lib" / "include").is_dir():
        errors.extend(check_lib_headers(root))
    for error in errors:
        print(error)
    print(f"APA code style: components={len(selected)} errors={len(errors)}")
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
