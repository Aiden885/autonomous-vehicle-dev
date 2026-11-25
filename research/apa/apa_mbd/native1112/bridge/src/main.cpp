#include "ApaModule.h"
#include "apa_zmq_bridge.h"

#include <google/protobuf/text_format.h>
#include <csignal>
#include <fstream>
#include <iostream>
#include <iterator>

namespace {
volatile std::sig_atomic_t stopping = 0;

void stop(int) {
  stopping = 1;
}
}

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: apa1112_bridge <apa.pt>\n";
    return 2;
  }
  std::ifstream stream(argv[1]);
  if (!stream) {
    std::cerr << "Cannot open APA configuration: " << argv[1] << '\n';
    return 2;
  }
  const std::string text{std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
  pangu::modules::ApaConfig config;
  if (!google::protobuf::TextFormat::ParseFromString(text, &config) || !config.has_params()) {
    std::cerr << "Invalid APA configuration\n";
    return 2;
  }
  pangu::modules::ApaZmqInputBridge input;
  pangu::modules::ApaZmqOutputBridge output;
  pangu::modules::apa controller;
  if (!controller.Init(config.params().DebugString()) || !input.Init() || !output.Init()) {
    std::cerr << "Failed to initialize native APA runtime or ZeroMQ sockets\n";
    return 1;
  }
  controller.setApaPublisher([&output](const auto& message) { return output.Publish(message); });
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);

  int status = 0;
  while (!stopping && status == 0) {
    if (!input.Poll(static_cast<int>(config.params().timer_duration()))) {
      if (!stopping) {
        std::cerr << "APA input poll failed\n";
        status = 1;
      }
    } else {
      if (input.HasFreshInput()) controller.apa_inputCallback(input.GetInput());
      // The original node handles duplicate revisions and worker deadlines.
      if (!controller.Proc() || controller.publisherFailed()) status = 1;
    }
  }
  return status;
}
