#pragma once
#include "FuncModule.hpp"

namespace apa {

struct ScaleValueTraits {
  struct Input {
    Integer x;
  };
  struct Output {
    Integer scaled;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class ScaleValue final : public FuncModule<ScaleValueTraits> {
 public:
  explicit ScaleValue(Param param = Param{}, State state = State{})
      : FuncModule<ScaleValueTraits>(std::move(param), std::move(state)) {}

  void run(const Input& input, Output& output) override;
};

} // namespace apa
