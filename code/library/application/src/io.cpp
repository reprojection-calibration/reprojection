#include "io.hpp"

#include <format>
#include <fstream>

#include "application/cli_utils.hpp"
#include "config/config_loading.hpp"
#include "database/calib_db.hpp"
#include "logging/logging.hpp"

namespace reprojection::application {

namespace {

auto const log{logging::Get("application")};

}

std::optional<PathConfig> ParseCommandLineInput(int const argc, char const* const argv[]) {
    auto const config_path{GetCommandOption(argv, argv + argc, "--config")};
    if (not config_path) {
        log->error(logging::ToOneLineJson({{"msg", "Missing --config flag"}}));
        return std::nullopt;
    }

    auto const data_path{GetCommandOption(argv, argv + argc, "--data")};
    if (not data_path) {
        log->error(logging::ToOneLineJson({{"msg", "Missing --data flag"}}));
        return std::nullopt;
    }

    auto const workspace_path{GetCommandOption(argv, argv + argc, "--workspace")};
    if (not workspace_path) {
        log->error(logging::ToOneLineJson({{"msg", "Missing --workspace flag"}}));
        return std::nullopt;
    }

    PathConfig const path_config{*config_path, *data_path, *workspace_path};

    log->info(logging::ToOneLineJson({{"config_path", path_config.config_path.string()},
                                      {"data_path", path_config.data_path.string()},
                                      {"workspace_dir", path_config.workspace_dir.string()}}));

    return path_config;
}

// TODO(Jack): This method is essentially a converter from the underlying code which throws exceptions to this top level
// interface method which returns std:nullopt and logs instead.
std::optional<toml::table> LoadConfig(fs::path const& cfg_path) {
    std::optional<toml::table> cfg;
    try {
        cfg = config::LoadConfigFile(cfg_path);
        log->info(logging::ToOneLineJson({{"config_path", cfg_path.string()}, {"config", logging::ToJson(*cfg)}}));

        return cfg;
    } catch (std::exception const& e) {
        log->error(logging::ToOneLineJson({{"msg", e.what()}}));

        return std::nullopt;
    }
}

fs::path OutputPath(fs::path const& workspace_dir, fs::path const& data_path, std::string const& extension) {
    // Handle the case that the input data is a file (ex. ROS1 bag) or a folder (ex. ROS2 bag). A folder can be passed
    // with or without a trailing slash, therefore we always add one (it does nothing if there already is one).
    std::string const data_name{fs::is_regular_file(data_path) ? data_path.stem().string()
                                                               : (data_path / "").parent_path().filename().string()};

    return workspace_dir / (data_name + extension);
}

std::optional<SqlitePtr> Open(fs::path const& workspace_dir, fs::path const& data_path) {
    if (std::error_code code; not fs::is_directory(workspace_dir, code)) {
        log->error(logging::ToOneLineJson({{"workspace_dir", workspace_dir.string()},
                                           {"error_code", {{"value", code.value()}, {"message", code.message()}}}}));
        return std::nullopt;
    } else if (not fs::exists(data_path, code)) {
        // TODO(Jack): The error code message does not make sense to me here. This is why I added the 'fs::exists':
        // false field. Otherwise the user would, for a non existent file or folder just see,
        //
        //      'error_code': {'value': 0, 'message': 'Success'}}
        //
        // which understandably does not communicate that this operation is messaging a failure... Not sure if I am
        // doing something wrong or just do not understand what the error code here actually represents.
        log->error(logging::ToOneLineJson({{"data_path", data_path.string()},
                                           {"fs::exists", false},
                                           {"error_code", {{"value", code.value()}, {"message", code.message()}}}}));
        return std::nullopt;
    }

    // If the database already exists then open it, if it does not exist then create and open it.
    fs::path const db_path{OutputPath(workspace_dir, data_path, ".calib.db3")};
    bool const db_exists{fs::exists(db_path)};
    log->info(logging::ToOneLineJson({{"db_path", db_path.string()}, {"exists", db_exists}}));

    return database::OpenCalibDb(db_path, not db_exists);
}

void SaveToml(toml::table const& table, fs::path const& path) {
    std::ofstream file{path};
    // By default toml++ indents the sub-tables, which is not common in toml files.
    file << toml::toml_formatter{table, toml::toml_formatter::default_flags & ~toml::format_flags::indent_sub_tables}
         << "\n";
    // The write is buffered, so we need to close the file to see if there was an error (ex. the disk is full).
    file.close();
    if (not file) {
        throw std::runtime_error(std::format("Could not write '{}'.", path.string()));
    }

    log->info(logging::ToOneLineJson({{"toml_path", path.string()}}));
}

}  // namespace reprojection::application
