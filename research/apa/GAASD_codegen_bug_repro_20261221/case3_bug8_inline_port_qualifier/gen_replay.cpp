#include "DirectBranchAssign.hpp"
#include <cstdio>

int main() {
  control::DirectBranchAssign m;
  control::DirectBranchAssignTraits::Output out{};
  m.run(control::DirectBranchAssignTraits::Input{true, 7}, out);
  if (out.result != 7) {
    std::fprintf(stderr, "[GEN FAIL] direct=true got=%d exp=7\n", out.result);
    return 1;
  }
  m.run(control::DirectBranchAssignTraits::Input{false, 7}, out);
  if (out.result != 14) {
    std::fprintf(stderr, "[GEN FAIL] direct=false got=%d exp=14\n", out.result);
    return 1;
  }
  std::printf("BUG8_GEN_PASS\n");
  return 0;
}
