#include "SelectValue.hpp"
#include <cstdio>
#include <cstdlib>

int main() {
  apa::SelectValue m;
  apa::SelectValueTraits::Output out{};
  m.run(apa::SelectValueTraits::Input{true, 10, 20}, out);
  if (out.selected != 10) {
    std::fprintf(stderr, "[ORIG FAIL] useA=true got=%d exp=10\n", out.selected);
    return 1;
  }
  m.run(apa::SelectValueTraits::Input{false, 10, 20}, out);
  if (out.selected != 20) {
    std::fprintf(stderr, "[ORIG FAIL] useA=false got=%d exp=20\n", out.selected);
    return 1;
  }
  std::printf("BUG7_ORIG_PASS\n");
  return 0;
}
