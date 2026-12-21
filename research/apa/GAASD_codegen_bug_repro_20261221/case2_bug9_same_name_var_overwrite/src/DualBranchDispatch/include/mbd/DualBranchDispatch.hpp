#pragma once
#include "BranchWorkerA.hpp"
#include "BranchWorkerB.hpp"
#include "FuncModule.hpp"

namespace apa {

struct DualBranchDispatchTraits {
  struct Input {
    Boolean runA;
    Boolean runB;
    Integer valA;
    Integer valB;
  };
  struct Output {
    Integer outA;
    Integer outB;
  };
  struct Param {};
  struct State {};
  struct Sub {
    BranchWorkerA workerA;
    BranchWorkerB workerB;
  };
};

class DualBranchDispatch final : public FuncModule<DualBranchDispatchTraits> {
 public:
  explicit DualBranchDispatch(Param param = Param{}, State state = State{})
      : FuncModule<DualBranchDispatchTraits>(
            Sub{
                BranchWorkerA(BranchWorkerATraits::Param{}, BranchWorkerATraits::State{}),
                BranchWorkerB(BranchWorkerBTraits::Param{}, BranchWorkerBTraits::State{})},
            std::move(param), std::move(state)) {}

  void run(const Input& input, Output& output) override;
};

} // namespace apa
