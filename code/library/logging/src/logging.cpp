#include "logging/logging.hpp"

#include <spdlog/cfg/env.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include <memory>
#include <sstream>

namespace reprojection::logging {

std::shared_ptr<spdlog::logger> Get(std::string const& name) {
    auto logger{spdlog::get(name)};
    if (not logger) {
        spdlog::cfg::load_env_levels();

        logger = spdlog::stdout_color_mt(name);

        char const* const log_pattern{std::getenv("SPDLOG_PATTERN")};
        std::string const pattern{log_pattern ? log_pattern : "[%H:%M:%S] [%n] [%l] %v"};
        logger->set_pattern(pattern);
    }

    return logger;
}  // LCOV_EXCL_LINE

std::string ToOneLineJson(Json const& json) {
    // NOTE(Jack): By default dump() throws on text that is not valid UTF-8 (ex. an odd file path). A log message should
    // never stop a calibration, so we replace the invalid characters instead.
    return json.dump(-1, ' ', false, Json::error_handler_t::replace);
}

std::string ToOneLineJson(StepLogInfo const& info, Json const& fields) {
    Json json{{"step_type", ToString(info.type)}, {"step_id", info.step_id.value}};
    if (info.asset_id) {
        json["asset_id"] = info.asset_id->value;
    }
    json.update(fields);

    return ToOneLineJson(json);
}

Json ToJson(toml::table const& table) {
    std::ostringstream oss;
    oss << toml::json_formatter{table};

    return Json::parse(oss.str());
}

}  // namespace reprojection::logging
