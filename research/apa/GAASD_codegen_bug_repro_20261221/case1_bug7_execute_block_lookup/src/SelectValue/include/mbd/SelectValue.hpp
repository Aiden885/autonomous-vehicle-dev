#pragma once
#include "FuncModule.hpp"
#include "IdentityLeaf.hpp"

namespace apa {

struct SelectValueTraits {
  struct Input {
    Boolean useA;
    Integer a;
    Integer b;
  };
  struct Output {
    Integer selected;
  };
  struct Param {};
  struct State {};
  struct Sub {
    IdentityLeaf pass;
  };
};

class SelectValue final : public FuncModule<SelectValueTraits> {
 public:
  explicit SelectValue(Param param = Param{}, State state = State{})
      : FuncModule<SelectValueTraits>(
            Sub{IdentityLeaf(IdentityLeafTraits::Param{}, IdentityLeafTraits::State{})},
            std::move(param), std::move(state)) {}

  void run(const Input& input, Output& output) override;
};

} // namespace apa
