#!/usr/bin/env python3
"""Check vendored APA 1112 bytes, independently of the runtime test suite."""

import argparse
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import os
from pathlib import Path
import stat
import sys
from tempfile import TemporaryDirectory
import unittest
from zipfile import BadZipFile, ZipFile


APA_PREFIX = "apa/apa/"
TEST_DIRS = {"test", "tests"}


def is_test(name):
    return name.partition("/")[0] in TEST_DIRS and "/" in name


def archive_files(archive):
    files = {}
    for entry in archive.infolist():
        if entry.is_dir() or not entry.filename.startswith(APA_PREFIX):
            continue
        name = entry.filename[len(APA_PREFIX):]
        if any(part in ("", ".", "..") for part in name.split("/")) or "\\" in name:
            raise ValueError(f"invalid ZIP member: {entry.filename}")
        if name in files:
            raise ValueError(f"duplicate ZIP member: {entry.filename}")
        if stat.S_ISLNK(entry.external_attr >> 16):
            raise ValueError(f"ZIP member is a symlink: {entry.filename}")
        files[name] = entry
    if not any(not is_test(name) for name in files):
        raise ValueError(f"no production files under {APA_PREFIX} in the ZIP")
    return files


def raise_walk_error(error):
    raise error


def vendor_files(vendor):
    root = vendor / APA_PREFIX.rstrip("/")
    if not root.is_dir() or root.is_symlink() or root.parent.is_symlink():
        raise ValueError(f"expected a vendored directory at {root}")
    files = {}
    for directory, dirs, names in os.walk(root, onerror=raise_walk_error):
        for component in dirs + names:
            path = Path(directory) / component
            if path.is_symlink():
                raise ValueError(f"vendor entry is a symlink: {path}")
        for name in names:
            path = Path(directory) / name
            if not path.is_file():
                raise ValueError(f"vendor entry is not a regular file: {path}")
            files[path.relative_to(root).as_posix()] = path
    return files


def differences(archive, expected, actual):
    for name in sorted(expected.keys() | actual.keys()):
        if name not in actual:
            yield name, "missing"
        elif name not in expected:
            yield name, "extra"
        elif archive.read(expected[name]) != actual[name].read_bytes():
            yield name, "changed"


def check_baseline(archive_path, vendor):
    groups = {"production": [], "tests": []}
    with ZipFile(archive_path) as archive:
        expected = archive_files(archive)
        for name, status in differences(archive, expected, vendor_files(vendor)):
            group = "tests" if is_test(name) else "production"
            groups[group].append(f"  {status}: {name}")

    production = groups["production"]
    count = sum(not is_test(name) for name in expected)
    result = "FAIL" if production else "PASS"
    print(f"Production baseline: {result} ({count} ZIP files, {len(production)} differences)")
    for line in production:
        print(line)
    tests = groups["tests"]
    print(f"Vendor tests (informational): {len(tests)} differences")
    for line in tests:
        print(line)
    return int(bool(production))


def main(argv=None):
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(
        description=__doc__, epilog="Exit status: 0 match, 1 production drift, 2 check error."
    )
    parser.add_argument("--archive", type=Path, default=project.parent / "apa_1112.zip",
                        help="reference ZIP (default: ../apa_1112.zip relative to apa_mbd)")
    parser.add_argument("--vendor", type=Path, default=project / "native1112/vendor",
                        help="vendor directory containing apa/apa (default: native1112/vendor)")
    parser.add_argument("--self-test", action="store_true", help="run isolated checker tests")
    args = parser.parse_args(argv)
    if args.self_test:
        return run_self_tests()
    try:
        return check_baseline(args.archive, args.vendor)
    except (BadZipFile, OSError, RuntimeError, ValueError) as error:
        print(f"cannot check baseline: {error}", file=sys.stderr)
        return 2


class BaselineCheckTests(unittest.TestCase):
    def setUp(self):
        scratch = TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.archive = Path(scratch.name) / "apa_1112.zip"
        self.vendor = Path(scratch.name) / "vendor"
        self.files = {
            "module_lib/algorithm.c": b"int sample;\r\n",
            "module_lib/api.h": b"extern int sample;\n",
            "tests/regression.c": b"/* original test */\n",
            "test/smoke.c": b"/* original smoke test */\n",
        }
        self.write_archive(self.files)
        for name, data in self.files.items():
            self.write_vendor(name, data)

    def write_archive(self, files):
        with ZipFile(self.archive, "w") as archive:
            for name, data in files.items():
                archive.writestr("apa/apa/" + name, data)

    def write_vendor(self, name, data):
        path = self.vendor / "apa/apa" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)

    def check(self):
        out, err = StringIO(), StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            status = main(["--archive", str(self.archive), "--vendor", str(self.vendor)])
        return status, out.getvalue() + err.getvalue()

    def test_exact_match_passes(self):
        status, output = self.check()
        self.assertEqual(status, 0, output)
        self.assertIn("PASS", output)

    def test_production_drift_fails_even_if_only_line_endings_changed(self):
        self.write_vendor("module_lib/algorithm.c", b"int sample;\n")
        (self.vendor / "apa/apa/module_lib/api.h").unlink()
        self.write_vendor("module_lib/extra.inc", b"unexpected\n")
        status, output = self.check()
        self.assertEqual(status, 1, output)
        self.assertIn("changed: module_lib/algorithm.c", output)
        self.assertIn("missing: module_lib/api.h", output)
        self.assertIn("extra: module_lib/extra.inc", output)

    def test_test_only_drift_is_reported_separately(self):
        self.write_vendor("tests/regression.c", b"/* revised test */\n")
        (self.vendor / "apa/apa/test/smoke.c").unlink()
        self.write_vendor("tests/added.c", b"/* new test */\n")
        status, output = self.check()
        self.assertEqual(status, 0, output)
        self.assertIn("PASS", output)
        self.assertIn("Vendor tests (informational)", output)
        self.assertIn("changed: tests/regression.c", output)
        self.assertIn("missing: test/smoke.c", output)
        self.assertIn("extra: tests/added.c", output)

    def test_missing_baseline_cannot_pass(self):
        self.write_archive({"tests/regression.c": b"no production files"})
        status, output = self.check()
        self.assertEqual(status, 2, output)
        self.assertIn("no production files", output)

    def test_invalid_zip_cannot_pass(self):
        self.archive.write_bytes(b"not a zip")
        status, output = self.check()
        self.assertEqual(status, 2, output)
        self.assertIn("cannot check baseline", output)


def run_self_tests():
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(BaselineCheckTests)
    return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
