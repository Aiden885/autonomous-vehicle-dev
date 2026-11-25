"""Typed scalar leaves of sparse spec fixtures. Unspecified inputs keep C++ defaults."""

import math
import re


INTEGER_LIMITS = {"Integer": (-2**31, 2**31 - 1), "UInteger": (0, 2**32 - 1),
                  "std::uint64_t": (0, 2**64 - 1)}


def fixture_frames(case):
    """Frame zero starts from defaults; follow-up inputs patch the preceding inputs."""
    later = case.get("follow_up", [])
    if not isinstance(later, list) or any(not isinstance(frame, dict) for frame in later):
        raise ValueError("follow_up: expected an array of input/output objects")
    return (case, *later)


def fixture_values(value, fields, types, symbols, port):
    def visit(item, kind, access):
        if isinstance(kind, dict):
            if not isinstance(item, dict) or not item:
                raise ValueError(f"{access}: fixture must assert or set at least one value")
            for name, nested in item.items():
                if name not in kind:
                    raise ValueError(f"{access}: unknown field {name!r}")
                yield from visit(nested, kind[name].type, f"{access}.{name}")
        elif kind in types:
            yield from visit(item, types[kind], access)
        elif array := re.fullmatch(r"std::array<(.+),(\d+)>", kind):
            if not isinstance(item, list) or not 0 < len(item) <= int(array[2]):
                raise ValueError(f"{access}: expected nonempty array prefix of at most {array[2]} elements")
            for index, nested in enumerate(item):
                yield from visit(nested, array[1], f"{access}[{index}]")
        else:
            validate_scalar(item, kind, symbols, access)
            yield access, kind, item

    return list(visit(value, fields, port))


def validate_scalar(value, kind, symbols, access):
    if kind == "Boolean":
        valid, expected = type(value) is bool, "a Boolean"
    elif kind == "Real":
        valid = type(value) in (int, float) and abs(value) <= 1.7976931348623157e308
        valid = valid and math.isfinite(value)
        expected = "a finite Real"
    elif kind in INTEGER_LIMITS:
        low, high = INTEGER_LIMITS[kind]
        valid, expected = type(value) is int and low <= value <= high, f"a {kind} in [{low}, {high}]"
    else:
        valid = isinstance(value, str) and symbols.get(value) == kind
        expected = f"a registered {kind} enumerator"
    if not valid:
        raise ValueError(f"{access}: expected {expected}")
