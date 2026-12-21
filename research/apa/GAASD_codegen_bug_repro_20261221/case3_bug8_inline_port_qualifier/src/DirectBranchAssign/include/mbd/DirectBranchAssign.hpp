#pragma once
#include "FuncModule.hpp"
#include "ScaleValue.hpp"

namespace apa {

struct DirectBranchAssignTraits {
  struct Input {
    Boolean useDirectInput;
    Integer rawX;
  };
  struct Output {
    Integer result;
  };
  struct Param {};
  struct State {};
  struct Sub {
    ScaleValue scaler;
  };
};

class DirectBranchAssign final : public FuncModule<DirectBranchAssignTraits> {
 public:
  explicit DirectBranchAssign(Param param = Param{}, State state = State{})
      : FuncModule<DirectBranchAssignTraits>(
            Sub{ScaleValue(ScaleValueTraits::Param{}, ScaleValueTraits::State{})},
            std::move(param), std::move(state)) {}

  void run(const Input& input, Output& output) override;
};

} // namespace apa
