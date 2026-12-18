#include "apa_config_text.h"

#include <cctype>
#include <cstdlib>
#include <string>

namespace pangu::modules {
namespace {

struct Scanner {
  const std::string& src;
  size_t pos = 0;

  void skipSpaceAndComments() {
    while (pos < src.size()) {
      const unsigned char ch = static_cast<unsigned char>(src[pos]);
      if (std::isspace(ch)) {
        ++pos;
      } else if (ch == '#') {
        while (pos < src.size() && src[pos] != '\n') ++pos;
      } else {
        break;
      }
    }
  }

  bool eof() {
    skipSpaceAndComments();
    return pos >= src.size();
  }

  char peek() {
    skipSpaceAndComments();
    return pos < src.size() ? src[pos] : '\0';
  }

  bool consume(char expected) {
    if (peek() != expected) return false;
    ++pos;
    return true;
  }

  bool readIdent(std::string& out) {
    skipSpaceAndComments();
    const size_t start = pos;
    while (pos < src.size()) {
      const unsigned char ch = static_cast<unsigned char>(src[pos]);
      if (std::isalnum(ch) || ch == '_') {
        ++pos;
      } else {
        break;
      }
    }
    if (pos == start) return false;
    out.assign(src, start, pos - start);
    return true;
  }

  bool readString(std::string& out) {
    if (!consume('"')) return false;
    out.clear();
    while (pos < src.size()) {
      const char ch = src[pos++];
      if (ch == '"') return true;
      if (ch == '\\') {
        if (pos >= src.size()) return false;
        const char esc = src[pos++];
        switch (esc) {
          case 'n': out.push_back('\n'); break;
          case 'r': out.push_back('\r'); break;
          case 't': out.push_back('\t'); break;
          default: out.push_back(esc); break;
        }
      } else {
        out.push_back(ch);
      }
    }
    return false;
  }

  bool readToken(std::string& out) {
    skipSpaceAndComments();
    const size_t start = pos;
    while (pos < src.size()) {
      const unsigned char ch = static_cast<unsigned char>(src[pos]);
      if (std::isspace(ch) || ch == '#' || ch == '{' || ch == '}' || ch == ':') break;
      ++pos;
    }
    if (pos == start) return false;
    out.assign(src, start, pos - start);
    return true;
  }

  bool readDouble(double& out) {
    if (!consume(':')) return false;
    std::string tok;
    if (!readToken(tok)) return false;
    char* end = nullptr;
    out = std::strtod(tok.c_str(), &end);
    return end != tok.c_str() && *end == '\0';
  }

  bool readUInt32(uint32_t& out) {
    if (!consume(':')) return false;
    std::string tok;
    if (!readToken(tok)) return false;
    if (!tok.empty() && tok.front() == '-') return false;
    char* end = nullptr;
    const unsigned long val = std::strtoul(tok.c_str(), &end, 10);
    if (end == tok.c_str() || *end != '\0') return false;
    out = static_cast<uint32_t>(val);
    return true;
  }

  bool readBool(bool& out) {
    if (!consume(':')) return false;
    std::string tok;
    if (!readToken(tok)) return false;
    if (tok == "true") { out = true; return true; }
    if (tok == "false") { out = false; return true; }
    return false;
  }

  bool readStringField(std::string& out) {
    if (!consume(':')) return false;
    return readString(out);
  }

  bool skipBracedBlock() {
    if (!consume('{')) return false;
    int depth = 1;
    while (depth > 0) {
      skipSpaceAndComments();
      if (pos >= src.size()) return false;
      const char ch = src[pos];
      if (ch == '"') {
        std::string dummy;
        if (!readString(dummy)) return false;
      } else {
        ++pos;
        if (ch == '{') ++depth;
        else if (ch == '}') --depth;
      }
    }
    return true;
  }
};

bool parseExecutionLimits(Scanner& s, ApaExecutionLimits* out) {
  if (!s.consume('{')) return false;
  while (s.peek() != '}') {
    std::string key;
    if (!s.readIdent(key)) return false;
    double val = 0.0;
    if (!s.readDouble(val)) return false;
    if (key == "cusp_position_m") out->set_cusp_position_m(val);
    else if (key == "cusp_yaw_rad") out->set_cusp_yaw_rad(val);
    else if (key == "goal_position_m") out->set_goal_position_m(val);
    else if (key == "goal_yaw_rad") out->set_goal_yaw_rad(val);
    else if (key == "standstill_speed_mps") out->set_standstill_speed_mps(val);
    else if (key == "cusp_dwell_sec") out->set_cusp_dwell_sec(val);
    else if (key == "goal_dwell_sec") out->set_goal_dwell_sec(val);
    else if (key == "gear_dwell_sec") out->set_gear_dwell_sec(val);
    else if (key == "reference_distance_m") out->set_reference_distance_m(val);
    else if (key == "reference_yaw_rad") out->set_reference_yaw_rad(val);
    else return false;
  }
  return s.consume('}');
}

bool parsePlanningLimits(Scanner& s, ApaPlanningLimits* out) {
  if (!s.consume('{')) return false;
  while (s.peek() != '}') {
    std::string key;
    if (!s.readIdent(key)) return false;
    if (key == "max_attempts") {
      uint32_t uval = 0;
      if (!s.readUInt32(uval)) return false;
      out->set_max_attempts(uval);
      continue;
    }
    double val = 0.0;
    if (!s.readDouble(val)) return false;
    if (key == "attempt_timeout_sec") out->set_attempt_timeout_sec(val);
    else if (key == "recovery_timeout_sec") out->set_recovery_timeout_sec(val);
    else if (key == "retry_delay_sec") out->set_retry_delay_sec(val);
    else return false;
  }
  return s.consume('}');
}

bool parseParams(Scanner& s, ApaParams* out) {
  if (!s.consume('{')) return false;
  while (s.peek() != '}') {
    std::string key;
    if (!s.readIdent(key)) return false;
    if (key == "execution_limits") {
      if (!parseExecutionLimits(s, out->mutable_execution_limits())) return false;
    } else if (key == "planning_limits") {
      if (!parsePlanningLimits(s, out->mutable_planning_limits())) return false;
    } else if (key == "work_root") {
      std::string str;
      if (!s.readStringField(str)) return false;
      out->set_work_root(str);
    } else if (key == "enable_control") {
      bool bval = false;
      if (!s.readBool(bval)) return false;
      out->set_enable_control(bval);
    } else {
      double val = 0.0;
      if (!s.readDouble(val)) return false;
      if (key == "timer_duration") out->set_timer_duration(val);
      else if (key == "target_speed_mps") out->set_target_speed_mps(val);
      else if (key == "max_accel_mps2") out->set_max_accel_mps2(val);
      else if (key == "max_steer_rad") out->set_max_steer_rad(val);
      else if (key == "forward_ref_speed_mps") out->set_forward_ref_speed_mps(val);
      else if (key == "reverse_ref_speed_mps") out->set_reverse_ref_speed_mps(val);
      else if (key == "terminal_keep_speed_mps") out->set_terminal_keep_speed_mps(val);
      else if (key == "minimum_tracking_speed_mps") out->set_minimum_tracking_speed_mps(val);
      else if (key == "slowdown_distance_m") out->set_slowdown_distance_m(val);
      else if (key == "control_period_sec") out->set_control_period_sec(val);
      else if (key == "cusp_approach_speed_mps") out->set_cusp_approach_speed_mps(val);
      else if (key == "short_segment_length_m") out->set_short_segment_length_m(val);
      else if (key == "short_segment_speed_mps") out->set_short_segment_speed_mps(val);
      else return false;
    }
  }
  return s.consume('}');
}

} // namespace

bool ParseApaConfigText(const std::string& text, ApaConfig* out) {
  if (!out) return false;
  out->Clear();
  Scanner s{text};
  while (!s.eof()) {
    std::string key;
    if (!s.readIdent(key)) return false;
    if (key == "basic") {
      if (!s.skipBracedBlock()) return false;
    } else if (key == "params") {
      if (!parseParams(s, out->mutable_params())) return false;
    } else {
      return false;
    }
  }
  return true;
}

} // namespace pangu::modules
