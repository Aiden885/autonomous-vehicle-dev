#pragma once

#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <utility>

namespace pangu::modules { class ApaOutput; }

namespace icvos::adapter {
// Standalone adapter for the original node's framework entry points. The runner
// owns scheduling and calls the original typed input callback directly.
class IcvosBaseModule {
 public:
  explicit IcvosBaseModule(std::string name) : module_name_(std::move(name)) {}
  virtual ~IcvosBaseModule() = default;
  virtual bool Init(const std::string&) = 0;
  virtual bool InitIO() = 0;
  virtual bool Proc() = 0;
  virtual bool LoadConfig(const std::string&) = 0;
  virtual void SetVersion() = 0;

  void setApaPublisher(std::function<bool(const pangu::modules::ApaOutput&)> callback) {
    publish_ = std::move(callback);
  }
  bool publisherFailed() const { return publisherFailed_; }

 protected:
  void publishApa(const std::shared_ptr<pangu::modules::ApaOutput>& message) {
    if (!publish_ || !message || !publish_(*message)) publisherFailed_ = true;
  }
  std::string module_name_;

 private:
  std::function<bool(const pangu::modules::ApaOutput&)> publish_;
  bool publisherFailed_ = false;
};

template <typename... Args>
void apaRuntimeLog(const char* level, const char* message, const Args&... args) {
  std::cerr << "[apa1112 " << level << "] " << message;
  ((std::cerr << ' ' << args), ...);
  std::cerr << '\n';
}
}

#define DECLARE_CALLBACK(port, type) void unusedCallback_##port()
#define DEFINE_CALLBACK_HEAD(node, port, type) void node::unusedCallback_##port()
#define GET_TRIGGER_MSG_DATA_PROTO(var, type) static_cast<const type*>(nullptr)
#define DECLARE_PUBLISHER(port, type)
#define DECLARE_SUBSCRIBER(port)
#define REGISTER_NODE_DECLARE(node)
#define REGISTER_NODE_DEFINE(node)
#define REGISTER_CALLBACK(node, port, type)
#define SETVERSION(...)
#define SHOWVERSION()
#define CREATE_TIMER_TASK(...) true
#define CREATE_OUTPUT_RETURN_IF_ERROR(...)
#define CREATE_INPUT_RETURN_IF_ERROR(...)
#define PLOG_ERROR(...) ::icvos::adapter::apaRuntimeLog("error", __VA_ARGS__)
#define PLOG_INFO(...)
#define PLOG_WARN(...) ::icvos::adapter::apaRuntimeLog("warning", __VA_ARGS__)
#define PUB_MSG(port, message) publishApa(message)
