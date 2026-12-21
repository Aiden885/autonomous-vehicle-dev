#include "DualBranchDispatch.hpp"
#include <cstdio>

int main() {
  apa::DualBranchDispatch m;
  apa::DualBranchDispatchTraits::Output out{};
  m.run(apa::DualBranchDispatchTraits::Input{true, false, 10, 20}, out);
  if (out.outA != 10 || out.outB != 0) {
    std::fprintf(stderr, "[ORIG FAIL] (true,false) got=(%d,%d) exp=(10,0)\n", out.outA, out.outB);
    return 1;
  }
  m.run(apa::DualBranchDispatchTraits::Input{false, true, 10, 20}, out);
  if (out.outA != 0 || out.outB != 20) {
    std::fprintf(stderr, "[ORIG FAIL] (false,true) got=(%d,%d) exp=(0,20)\n", out.outA, out.outB);
    return 1;
  }
  std::printf("BUG9_ORIG_PASS\n");
  return 0;
}
