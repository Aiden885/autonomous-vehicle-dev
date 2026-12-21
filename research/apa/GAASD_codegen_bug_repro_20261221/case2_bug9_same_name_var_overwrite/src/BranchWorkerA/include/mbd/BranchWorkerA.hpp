#pragma once
#include "FuncModule.hpp"

namespace apa {

struct BranchWorkerATraits {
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

class BranchWorkerA final : public FuncModule<BranchWorkerATraits> {
 public:
  explicit BranchWorkerA(Param param = Param{}, State state = State{})
      : FuncModule<BranchWorkerATraits>(std::move(param), std::move(state)) {}

  void run(const Input& input, Output& output) override;
};

} // namespace apa
