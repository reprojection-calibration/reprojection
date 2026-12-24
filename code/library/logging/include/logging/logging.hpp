#pragma once

#include <spdlog/spdlog.h>

#include <string>

#include <nlohmann/json.hpp>
#include <toml++/toml.hpp>

#include "types/database_types.hpp"

namespace reprojection::logging {

// NOTE(Jack): The ordered version keeps the keys in the order we write them, the default one sorts them alphabetically.
using Json = nlohmann::ordered_json;

std::shared_ptr<spdlog::logger> Get(std::string const& name);

/** \brief Format a log message as one line of valid JSON.
 */
std::string ToOneLineJson(Json const& json);

/** \brief Format a step's log message as one line of valid JSON, starting with the step info.
 */
std::string ToOneLineJson(StepLogInfo const& info, Json const& fields);

Json ToJson(toml::table const& table);

}  // namespace reprojection::logging
