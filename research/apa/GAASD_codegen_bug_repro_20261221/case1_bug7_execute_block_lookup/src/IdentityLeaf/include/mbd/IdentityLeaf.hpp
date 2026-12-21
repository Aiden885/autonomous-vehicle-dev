#pragma once
#include "FuncModule.hpp"

namespace apa {

struct IdentityLeafTraits {
  struct Input {
    Integer value;
  };
  struct Output {
    Integer out;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class IdentityLeaf final : public FuncModule<IdentityLeafTraits> {
 public:
  explicit IdentityLeaf(Param param = Param{}, State state = State{})
      : FuncModule<IdentityLeafTraits>(std::move(param), std::move(state)) {}

  void run(const Input& input, Output& output) override;
};

} // namespace apa
