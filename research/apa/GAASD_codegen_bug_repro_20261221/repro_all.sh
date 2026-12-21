#!/usr/bin/env bash
set -euo pipefail

# 一键复现 GAASD codegen 2.26.12.21 的 BUG-7 / BUG-9 / BUG-8
# 用法:
#   ./repro_all.sh                  # 默认 --from-json（仅需 gaas_codegen + clang++）
#   ./repro_all.sh --from-source    # 从 C++ 源码重跑 cmake + codescan-cpp + gaas_codegen + clang++
#   ./repro_all.sh --keep-out DIR   # 保留生成产物与日志到指定目录

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="from-json"
KEEP_OUT=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --from-json) MODE="from-json"; shift ;;
    --from-source) MODE="from-source"; shift ;;
    --keep-out) KEEP_OUT="$2"; shift 2 ;;
    -h|--help)
      sed -n '3,8p' "$0"
      exit 0
      ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
done

CODESCAN="${CODESCAN:-/home/aiden/gaasd_versions/gaasd-2.7.0.5/home/gaasd_server/codeTools/codescan-cpp}"
CODEGEN="${CODEGEN:-/home/aiden/gaasd_versions/gaasd-2.7.0.5/home/gaasd_server/codeTools/gaas_codegen}"
CXX="${CXX:-clang++}"
STUB_DIR="$SCRIPT_DIR/common/codegen_stub"

if [[ -n "$KEEP_OUT" ]]; then
  WORK="$KEEP_OUT"
  mkdir -p "$WORK"
  CLEANUP=0
else
  WORK="/tmp/gaasd_bug_repro_$$"
  mkdir -p "$WORK"
  CLEANUP=1
fi
trap 'if [[ "$CLEANUP" -eq 1 ]]; then rm -rf "$WORK"; fi' EXIT

echo "MODE=$MODE"
echo "CODEGEN=$CODEGEN"
[[ "$MODE" == "from-source" ]] && echo "CODESCAN=$CODESCAN"
echo "CXX=$CXX"
echo "WORK=$WORK"

export PYTHONDONTWRITEBYTECODE=1

python3 -B - "$SCRIPT_DIR" "$WORK" "$MODE" "$CODESCAN" "$CODEGEN" "$CXX" "$STUB_DIR" << 'PYEOF'
import os, sys, shutil, subprocess, json, glob, re

ROOT, WORK, MODE, CODESCAN, CODEGEN, CXX, STUB_DIR = sys.argv[1:8]

def run_cmd(cmd, log_path=None):
    p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if log_path:
        with open(log_path, "w", encoding="utf-8") as f:
            f.write(p.stdout)
    return p.returncode, p.stdout

def prepare_scan_dir(case_dir, cwork, exp_mbd_cnt):
    if MODE == "from-json":
        return os.path.join(ROOT, case_dir, "pre_scanned")
    src_dir = os.path.join(ROOT, case_dir, "src")
    bdir = os.path.join(cwork, "build")
    cc_dir = os.path.join(cwork, "cc_mbd")
    scan_dir = os.path.join(cwork, "scan_out")
    os.makedirs(cc_dir, exist_ok=True)
    rc, out = run_cmd(["cmake", "-S", src_dir, "-B", bdir, f"-DCMAKE_CXX_COMPILER={CXX}",
                       "-DCMAKE_BUILD_TYPE=Release", "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"])
    if rc != 0:
        raise RuntimeError(f"cmake failed for {case_dir}:\n{out}")
    rc, out = run_cmd(["cmake", "--build", bdir])
    if rc != 0:
        raise RuntimeError(f"build failed for {case_dir}:\n{out}")
    orig_bins = glob.glob(os.path.join(bdir, "*_orig_test"))
    assert len(orig_bins) == 1, f"expected 1 orig_test bin, got {orig_bins}"
    rc, out = run_cmd([orig_bins[0]])
    if rc != 0:
        raise RuntimeError(f"orig_test failed for {case_dir}:\n{out}")
    all_cc = json.load(open(os.path.join(bdir, "compile_commands.json"), encoding="utf-8"))
    mbd_cc = [e for e in all_cc if "/src/mbd/" in e.get("file", "") and e["file"].endswith(".cpp")]
    assert len(mbd_cc) == exp_mbd_cnt, f"{case_dir}: expected {exp_mbd_cnt} MBD files, got {len(mbd_cc)}"
    json.dump(mbd_cc, open(os.path.join(cc_dir, "compile_commands.json"), "w", encoding="utf-8"), indent=2)
    rc, sout = run_cmd([CODESCAN, cc_dir, "-o", scan_dir, "--project-root", src_dir,
                        "--variable-flow", "auto", "--no-cache", "--diagnostic-format", "legacy", "--progress", "off"],
                       os.path.join(cwork, "codescan.log"))
    if rc != 0:
        raise RuntimeError(f"codescan-cpp failed (rc={rc}) for {case_dir}:\n{sout[-800:]}")
    return scan_dir

def add_8hex_aliases(comp_dir):
    seen = set()
    for p in sorted(glob.glob(os.path.join(comp_dir, "*.json"))):
        d = json.load(open(p, encoding="utf-8"))
        if d.get("componentType") == "execute-block":
            h8 = d["originId"][:8]
            assert h8 not in seen, f"8-hex collision: {h8}"
            seen.add(h8)
            shutil.copy2(p, os.path.join(comp_dir, f"execute_{h8}.json"))
    return len(seen)

def compile_and_replay(gen_dir, replay_cpp, cwork, exe_name):
    cpps = sorted(glob.glob(os.path.join(gen_dir, "**", "*.cpp"), recursive=True))
    exe = os.path.join(cwork, exe_name)
    cmd = [CXX, "-std=c++2a", "-O2", "-Wall", "-Wextra",
           "-I", gen_dir, "-I", STUB_DIR,
           replay_cpp, os.path.join(STUB_DIR, "GlobalContext.cpp")] + cpps + ["-o", exe]
    crc, cout = run_cmd(cmd)
    if crc != 0:
        return crc, cout, -1, "SKIPPED"
    rrc, rout = run_cmd([exe])
    return crc, cout, rrc, rout

# --- Case 1: BUG-7 ---
c1 = "case1_bug7_execute_block_lookup"
w1 = os.path.join(WORK, c1); os.makedirs(w1, exist_ok=True)
s1 = prepare_scan_dir(c1, w1, 2)
g1_raw = os.path.join(w1, "gen_raw")
rc_raw, l_raw = run_cmd([CODEGEN, "--input-dir", os.path.join(s1, "component"),
                         "--scan-path", s1, "--output-dir", g1_raw], os.path.join(w1, "cg_raw.log"))
find_errs = len(re.findall(r"find_execute_block_json_path\(\).*未找到 execute-block JSON", l_raw))
crc1, cout1, rrc1, rout1 = compile_and_replay(g1_raw, os.path.join(ROOT, c1, "gen_replay.cpp"), w1, "raw_replay")
raw_cpp = open(os.path.join(g1_raw, "SelectValue", "SelectValue.cpp"), encoding="utf-8").read()
raw_if_blocks = re.findall(r"(?:if\s*\([^)]*\)|else)\s*\{([^}]*)\}", raw_cpp)
raw_empty = sum(1 for b in raw_if_blocks if not b.strip())

# Control: copy execute_<8hex>.json alias without changing JSON contents
st1 = os.path.join(w1, "stage_alias")
shutil.copytree(os.path.join(s1, "component"), os.path.join(st1, "component"))
shutil.copytree(os.path.join(s1, "dictionaryData"), os.path.join(st1, "dictionaryData"))
n1 = add_8hex_aliases(os.path.join(st1, "component"))
g1_al = os.path.join(w1, "gen_alias")
run_cmd([CODEGEN, "--input-dir", os.path.join(st1, "component"),
         "--scan-path", st1, "--output-dir", g1_al], os.path.join(w1, "cg_alias.log"))
crc1a, cout1a, rrc1a, rout1a = compile_and_replay(g1_al, os.path.join(ROOT, c1, "gen_replay.cpp"), w1, "alias_replay")

print(f"\n[Case 1: BUG-7] raw: find_err={find_errs} empty_if={raw_empty}/{len(raw_if_blocks)} replay_rc={rrc1} ({rout1.strip()})")
print(f"[Case 1: BUG-7] alias({n1}): comp_rc={crc1a} warns={len(re.findall('warning:', cout1a))} replay_rc={rrc1a} ({rout1a.strip()})")
if find_errs > 0 and raw_empty > 0 and rrc1 != 0 and rrc1a == 0:
    print("VERDICT: [BUG-7 REPRODUCED] (alias control passes 100%, confirming filename lookup mismatch)")
elif find_errs == 0 and raw_empty == 0 and rrc1 == 0:
    print("VERDICT: [BUG-7 FIXED]")
else:
    print("VERDICT: [BUG-7 UNEXPECTED]")

# --- Case 2: BUG-9 ---
c2 = "case2_bug9_same_name_var_overwrite"
w2 = os.path.join(WORK, c2); os.makedirs(w2, exist_ok=True)
s2 = prepare_scan_dir(c2, w2, 3)
g2 = os.path.join(w2, "gen_out")
run_cmd([CODEGEN, "--input-dir", os.path.join(s2, "component"),
         "--scan-path", s2, "--output-dir", g2], os.path.join(w2, "cg.log"))
crc2, cout2, rrc2, rout2 = compile_and_replay(g2, os.path.join(ROOT, c2, "gen_replay.cpp"), w2, "bug9_replay")
cpp2 = open(os.path.join(g2, "DualBranchDispatch", "DualBranchDispatch.cpp"), encoding="utf-8").read()
en_assigns = len(re.findall(r"^\s*enabled\s*=", cpp2, re.M))
val_assigns = len(re.findall(r"^\s*value\s*=", cpp2, re.M))

print(f"\n[Case 2: BUG-9] enabled_assigns={en_assigns} value_assigns={val_assigns} comp_rc={crc2} replay_rc={rrc2} ({rout2.strip()})")
if rrc2 != 0 and en_assigns >= 2:
    print("VERDICT: [BUG-9 REPRODUCED]")
elif rrc2 == 0:
    print("VERDICT: [BUG-9 FIXED]")
else:
    print("VERDICT: [BUG-9 UNEXPECTED]")

# --- Case 3: BUG-8 ---
c3 = "case3_bug8_inline_port_qualifier"
w3 = os.path.join(WORK, c3); os.makedirs(w3, exist_ok=True)
s3 = prepare_scan_dir(c3, w3, 2)
st3 = os.path.join(w3, "stage_alias")
shutil.copytree(os.path.join(s3, "component"), os.path.join(st3, "component"))
shutil.copytree(os.path.join(s3, "dictionaryData"), os.path.join(st3, "dictionaryData"))
n3 = add_8hex_aliases(os.path.join(st3, "component"))
g3 = os.path.join(w3, "gen_out")
run_cmd([CODEGEN, "--input-dir", os.path.join(st3, "component"),
         "--scan-path", st3, "--output-dir", g3], os.path.join(w3, "cg.log"))
crc3, cout3, rrc3, rout3 = compile_and_replay(g3, os.path.join(ROOT, c3, "gen_replay.cpp"), w3, "bug8_replay")
undecl = re.findall(r"use of undeclared identifier '([^']+)'", cout3)

print(f"\n[Case 3: BUG-8] alias({n3}): comp_rc={crc3} undeclared={undecl} replay_rc={rrc3} ({rout3.strip()})")
if crc3 != 0 and ("rawX" in undecl or "scaled" in undecl):
    print("VERDICT: [BUG-8 REPRODUCED]")
elif crc3 == 0 and rrc3 == 0:
    print("VERDICT: [BUG-8 FIXED]")
else:
    print("VERDICT: [BUG-8 UNEXPECTED]")
PYEOF
