#pragma once
#include "FuncModule.hpp"

namespace apa {

struct BranchWorkerBTraits {
  struct Input {
    Boolean enabled;
    Integer value;
  };
  struct Output {
    Integer result;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class BranchWorkerB final : public FuncModule<BranchWorkerBTraits> {
 public:
  explicit BranchWorkerB(Param param = Param{}, State state = State{})
      : FuncModule<BranchWorkerBTraits>(std::move(param), std::move(state)) {}

  void run(const Input& input, Output& output) override;
};

} // namespace apa
