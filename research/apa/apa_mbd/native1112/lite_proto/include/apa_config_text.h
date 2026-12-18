#pragma once

#include "apa_config.pb.h"
#include <string>

namespace pangu::modules {

/** @brief Parse apa.pt calibration text into ApaConfig using pure C++. */
bool ParseApaConfigText(const std::string& text, ApaConfig* out);

} // namespace pangu::modules
