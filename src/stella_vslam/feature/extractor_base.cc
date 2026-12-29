#include "stella_vslam/feature/extractor_base.h"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace stella_vslam {
namespace feature {

extractor_base::extractor_base(const orb_params* orb_params,
                               const std::vector<std::vector<float>>& mask_rects)
    : orb_params_(orb_params), mask_rects_(mask_rects) {
    image_pyramid_.resize(orb_params_->num_levels_);
}

void extractor_base::create_rectangle_mask(const unsigned int cols, const unsigned int rows) {
    if (rect_mask_.empty()) {
        rect_mask_ = cv::Mat(rows, cols, CV_8UC1, cv::Scalar(255));
    }
    for (const auto& mask_rect : mask_rects_) {
        const unsigned int x_min = std::round(cols * mask_rect.at(0));
        const unsigned int x_max = std::round(cols * mask_rect.at(1));
        const unsigned int y_min = std::round(rows * mask_rect.at(2));
        const unsigned int y_max = std::round(rows * mask_rect.at(3));
        cv::rectangle(rect_mask_, cv::Point2i(x_min, y_min), cv::Point2i(x_max, y_max), cv::Scalar(0), -1, cv::LINE_AA);
    }
}

void extractor_base::compute_image_pyramid(const cv::Mat& image) {
    image_pyramid_.at(0) = image;
    for (unsigned int level = 1; level < orb_params_->num_levels_; ++level) {
        const double scale = orb_params_->scale_factors_.at(level);
        const cv::Size size(std::round(image.cols * 1.0 / scale), std::round(image.rows * 1.0 / scale));
        cv::resize(image_pyramid_.at(level - 1), image_pyramid_.at(level), size, 0, 0, cv::INTER_LINEAR);
    }
}

std::vector<int> extractor_base::compute_level_quotas(const orb_params* orb_params,
                                                      const int max_keypoints,
                                                      const bool allocate_by_level) {
    const unsigned int num_levels = orb_params->num_levels_;
    const int total_max = std::max(0, max_keypoints);
    if (!allocate_by_level) {
        return std::vector<int>(num_levels, total_max);
    }

    std::vector<double> weights(num_levels, 0.0);
    double sum_weights = 0.0;
    for (unsigned int level = 0; level < num_levels; ++level) {
        const double s = static_cast<double>(orb_params->scale_factors_.at(level));
        weights[level] = 1.0 / (s * s);
        sum_weights += weights[level];
    }

    std::vector<int> quotas(num_levels, 0);
    long long allocated = 0;
    for (unsigned int level = 0; level < num_levels; ++level) {
        quotas[level] = static_cast<int>(std::floor(static_cast<double>(total_max) * weights[level] / sum_weights));
        allocated += quotas[level];
    }

    if (allocated > total_max) {
        long long excess = allocated - total_max;
        for (unsigned int level = 0; level < num_levels && excess > 0; ++level) {
            const int dec = static_cast<int>(std::min<long long>(quotas[level], excess));
            quotas[level] -= dec;
            excess -= dec;
        }
        allocated = total_max;
    }

    const int remainder = static_cast<int>(total_max - allocated);
    if (remainder > 0 && num_levels > 0) {
        quotas[0] += remainder;
    }
    return quotas;
}

} // namespace feature
} // namespace stella_vslam
