#include "application/version.hpp"

// cppcheck-suppress missingInclude
#include "generated/version.hpp"

namespace reprojection::application {

std::string_view Version() { return version; }

}  // namespace reprojection::application
