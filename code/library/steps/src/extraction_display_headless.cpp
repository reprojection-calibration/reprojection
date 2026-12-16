#include <stdexcept>

#include "extraction_display.hpp"

namespace reprojection::steps {

bool ShowExtraction(cv::Mat const&) {
    throw std::runtime_error(
        "'show_extraction' was requested but the library was built without GUI support (REPROJECTION_WITH_GUI=OFF).");
}

}  // namespace reprojection::steps
