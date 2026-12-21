#include "DirectBranchAssign.hpp"
#include <cstdio>

int main() {
  apa::DirectBranchAssign m;
  apa::DirectBranchAssignTraits::Output out{};
  m.run(apa::DirectBranchAssignTraits::Input{true, 7}, out);
  if (out.result != 7) {
    std::fprintf(stderr, "[ORIG FAIL] direct=true got=%d exp=7\n", out.result);
    return 1;
  }
  m.run(apa::DirectBranchAssignTraits::Input{false, 7}, out);
  if (out.result != 14) {
    std::fprintf(stderr, "[ORIG FAIL] direct=false got=%d exp=14\n", out.result);
    return 1;
  }
  std::printf("BUG8_ORIG_PASS\n");
  return 0;
}
