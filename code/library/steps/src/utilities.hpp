#pragma once

namespace reprojection::steps {

template <typename T>
T ValueOrThrow(std::expected<T, std::string> const& result) {
    if (not result) {
        throw std::runtime_error(result.error());  // LCOV_EXCL_LINE
    }

    return *result;
}

}  // namespace reprojection::steps
