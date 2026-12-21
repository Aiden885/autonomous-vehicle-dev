#include "DualBranchDispatch.hpp"
#include <cstdio>

int main() {
  control::DualBranchDispatch m;
  control::DualBranchDispatchTraits::Output out{};
  m.run(control::DualBranchDispatchTraits::Input{true, false, 10, 20}, out);
  if (out.outA != 10 || out.outB != 0) {
    std::fprintf(stderr, "[GEN FAIL] (true,false) got=(%d,%d) exp=(10,0)\n", out.outA, out.outB);
    return 1;
  }
  m.run(control::DualBranchDispatchTraits::Input{false, true, 10, 20}, out);
  if (out.outA != 0 || out.outB != 20) {
    std::fprintf(stderr, "[GEN FAIL] (false,true) got=(%d,%d) exp=(0,20)\n", out.outA, out.outB);
    return 1;
  }
  std::printf("BUG9_GEN_PASS\n");
  return 0;
}
