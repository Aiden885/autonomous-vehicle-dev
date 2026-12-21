#include "SelectValue.hpp"
#include <cstdio>

int main() {
  control::SelectValue m;
  control::SelectValueTraits::Output out{};
  m.run(control::SelectValueTraits::Input{true, 10, 20}, out);
  if (out.selected != 10) {
    std::fprintf(stderr, "[GEN FAIL] useA=true got=%d exp=10\n", out.selected);
    return 1;
  }
  m.run(control::SelectValueTraits::Input{false, 10, 20}, out);
  if (out.selected != 20) {
    std::fprintf(stderr, "[GEN FAIL] useA=false got=%d exp=20\n", out.selected);
    return 1;
  }
  std::printf("BUG7_GEN_PASS\n");
  return 0;
}
