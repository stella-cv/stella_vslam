#include "stella_vslam/feature/orb_extractor.h"
#include "stella_vslam/type.h"

#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/features2d.hpp>

#include <iostream>

#include <spdlog/spdlog.h>

namespace stella_vslam {
namespace feature {

liftfeat_params liftfeat_params::from_yaml(const YAML::Node& preprocessing_yaml) {
    liftfeat_params params;
    params.model_path_ = "liftfeat_core.onnx";
    if (!preprocessing_yaml || !preprocessing_yaml.IsMap()) {
        return params;
    }

    params.model_path_ = preprocessing_yaml["onnx_model_path"].as<std::string>("liftfeat_core.onnx");
    params.nms_radius_ = preprocessing_yaml["liftfeat_nms_radius"].as<int>(0);
    if (params.nms_radius_ < 0) {
        spdlog::warn("Preprocessing: invalid liftfeat_nms_radius ({}), falling back to 0", params.nms_radius_);
        params.nms_radius_ = 0;
    }
    params.conf_thresh_ = preprocessing_yaml["liftfeat_conf_thresh"].as<float>(0.015f);
    if (!std::isfinite(params.conf_thresh_) || params.conf_thresh_ < 0.0f) {
        spdlog::warn("Preprocessing: invalid liftfeat_conf_thresh ({}), falling back to 0.015", params.conf_thresh_);
        params.conf_thresh_ = 0.015f;
    }
    params.max_keypoints_ = preprocessing_yaml["liftfeat_max_keypoints"].as<int>(4096);
    if (params.max_keypoints_ < 1) {
        spdlog::warn("Preprocessing: invalid liftfeat_max_keypoints ({}), falling back to 4096", params.max_keypoints_);
        params.max_keypoints_ = 4096;
    }
    params.allocate_by_level_ = preprocessing_yaml["liftfeat_allocate_by_level"].as<bool>(false);
    return params;
}

orb_extractor::orb_extractor(const orb_params* orb_params,
                             const unsigned int min_area,
                             const descriptor_type desc_type,
                             const std::vector<std::vector<float>>& mask_rects,
                             const std::string& onnx_model_path)
    : orb_extractor(orb_params, min_area, desc_type, mask_rects,
                    liftfeat_params{onnx_model_path, 0, 0.015f, 4096, false}) {}

orb_extractor::orb_extractor(const orb_params* orb_params,
                             const unsigned int min_area,
                             const descriptor_type desc_type,
                             const std::vector<std::vector<float>>& mask_rects,
                             const liftfeat_params& liftfeat_params)
    : orb_params_(orb_params), mask_rects_(mask_rects), min_area_sqrt_(std::sqrt(min_area)), desc_type_(desc_type),
      liftfeat_params_(liftfeat_params) {
    // resize buffers according to the number of levels
    image_pyramid_.resize(orb_params_->num_levels_);
#ifdef USE_CUDA_EFFICIENT_DESCRIPTORS
    hash_sift_ = cv::cuda::HashSIFT::create(1.0, cv::cuda::HashSIFT::SIZE_256_BITS);
#endif
#ifdef ONNXRUNTIME_ENABLED
    if (desc_type_ == descriptor_type::LIFTFEAT) {
        if (liftfeat_params_.model_path_.empty()) {
            spdlog::warn("LiftFeat is selected but onnx_model_path is empty.");
        }
        else {
            try {
                liftfeat_extractor_ = std::make_unique<liftfeat_extractor>(
                    liftfeat_params_.model_path_,
                    liftfeat_params_.conf_thresh_,
                    liftfeat_params_.max_keypoints_,
                    liftfeat_params_.nms_radius_);
            }
            catch (const std::exception& e) {
                spdlog::warn("Failed to initialize LiftFeat extractor: {}", e.what());
            }
        }
    }
#endif
}

void orb_extractor::extract(const cv::_InputArray& in_image, const cv::_InputArray& in_image_mask,
                            std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors) {
    if (in_image.empty()) {
        return;
    }

    // get cv::Mat of image
    const auto image = in_image.getMat();

    // build image pyramid
    compute_image_pyramid(image);

    // mask initialization
    if (!mask_is_initialized_ && !mask_rects_.empty()) {
        create_rectangle_mask(image.cols, image.rows);
        mask_is_initialized_ = true;
    }

    if (desc_type_ == descriptor_type::LIFTFEAT) {
#ifdef ONNXRUNTIME_ENABLED
        extract_liftfeat(image, in_image_mask.getMat(), keypts, out_descriptors);
#else
        spdlog::warn("LiftFeat is selected but ONNX Runtime is not available. No keypoints will be extracted.");
        keypts.clear();
        out_descriptors.release();
#endif
    }
    else {
        extract_binary_descriptor(image, in_image_mask.getMat(), keypts, out_descriptors);
    }
}

void orb_extractor::create_rectangle_mask(const unsigned int cols, const unsigned int rows) {
    if (rect_mask_.empty()) {
        rect_mask_ = cv::Mat(rows, cols, CV_8UC1, cv::Scalar(255));
    }
    // draw masks
    for (const auto& mask_rect : mask_rects_) {
        // draw black rectangle
        const unsigned int x_min = std::round(cols * mask_rect.at(0));
        const unsigned int x_max = std::round(cols * mask_rect.at(1));
        const unsigned int y_min = std::round(rows * mask_rect.at(2));
        const unsigned int y_max = std::round(rows * mask_rect.at(3));
        cv::rectangle(rect_mask_, cv::Point2i(x_min, y_min), cv::Point2i(x_max, y_max), cv::Scalar(0), -1, cv::LINE_AA);
    }
}

void orb_extractor::compute_image_pyramid(const cv::Mat& image) {
    image_pyramid_.at(0) = image;
    for (unsigned int level = 1; level < orb_params_->num_levels_; ++level) {
        // determine the size of an image
        const double scale = orb_params_->scale_factors_.at(level);
        const cv::Size size(std::round(image.cols * 1.0 / scale), std::round(image.rows * 1.0 / scale));
        // resize
        cv::resize(image_pyramid_.at(level - 1), image_pyramid_.at(level), size, 0, 0, cv::INTER_LINEAR);
    }
}

void orb_extractor::compute_fast_keypoints(std::vector<std::vector<cv::KeyPoint>>& all_keypts, const cv::Mat& mask) const {
    all_keypts.resize(orb_params_->num_levels_);

    // An anonymous function which checks mask(image or rectangle)
    auto is_in_mask = [&mask](const unsigned int y, const unsigned int x, const float scale_factor) {
        return mask.at<unsigned char>(y * scale_factor, x * scale_factor) == 0;
    };

    constexpr unsigned int overlap = 6;
    constexpr unsigned int cell_size = 64;

#ifdef USE_OPENMP
#pragma omp parallel for schedule(dynamic)
#endif
    for (int64_t level = 0; level < orb_params_->num_levels_; ++level) {
        const float scale_factor = orb_params_->scale_factors_.at(level);

        constexpr unsigned int min_border_x = orb_patch_radius_;
        constexpr unsigned int min_border_y = orb_patch_radius_;
        const unsigned int max_border_x = image_pyramid_.at(level).cols - orb_patch_radius_;
        const unsigned int max_border_y = image_pyramid_.at(level).rows - orb_patch_radius_;

        const unsigned int width = max_border_x - min_border_x;
        const unsigned int height = max_border_y - min_border_y;

        const unsigned int num_cols = width / cell_size + 1;
        const unsigned int num_rows = height / cell_size + 1;

        std::vector<cv::KeyPoint> keypts_to_distribute;
        keypts_to_distribute.reserve(500);

        // To enable parallelization, set the environment variable OMP_MAX_ACTIVE_LEVELS to 2.
#ifdef USE_OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int64_t i = 0; i < num_rows; ++i) {
            const unsigned int min_y = min_border_y + i * cell_size;
            if (max_border_y - overlap <= min_y) {
                continue;
            }
            unsigned int max_y = min_y + cell_size + overlap;
            if (max_border_y < max_y) {
                max_y = max_border_y;
            }

            for (int64_t j = 0; j < num_cols; ++j) {
                const unsigned int min_x = min_border_x + j * cell_size;
                if (max_border_x - overlap <= min_x) {
                    continue;
                }
                unsigned int max_x = min_x + cell_size + overlap;
                if (max_border_x < max_x) {
                    max_x = max_border_x;
                }

                // Pass FAST computation if one of the corners of a patch is in the mask
                if (!mask.empty()) {
                    if (is_in_mask(min_y, min_x, scale_factor) || is_in_mask(max_y, min_x, scale_factor)
                        || is_in_mask(min_y, max_x, scale_factor) || is_in_mask(max_y, max_x, scale_factor)) {
                        continue;
                    }
                }

                std::vector<cv::KeyPoint> keypts_in_cell;
                cv::FAST(image_pyramid_.at(level).rowRange(min_y, max_y).colRange(min_x, max_x),
                         keypts_in_cell, orb_params_->ini_fast_thr_, true);

                // Re-compute FAST keypoint with reduced threshold if enough keypoint was not got
                if (keypts_in_cell.empty()) {
                    cv::FAST(image_pyramid_.at(level).rowRange(min_y, max_y).colRange(min_x, max_x),
                             keypts_in_cell, orb_params_->min_fast_thr_, true);
                }

                if (keypts_in_cell.empty()) {
                    continue;
                }

                for (auto& keypt : keypts_in_cell) {
                    keypt.pt.x += j * cell_size;
                    keypt.pt.y += i * cell_size;
                }

                if (!mask.empty()) {
                    std::vector<cv::KeyPoint> keypts_in_cell_masked;
                    for (auto&& keypt : keypts_in_cell) {
                        // Check if the keypoint is in the mask
                        if (is_in_mask(min_border_y + keypt.pt.y, min_border_x + keypt.pt.x, scale_factor)) {
                            continue;
                        }
                        keypts_in_cell_masked.push_back(std::move(keypt));
                    }
                    keypts_in_cell = std::move(keypts_in_cell_masked);
                }

#ifdef USE_OPENMP
#pragma omp critical
#endif
                {
                    keypts_to_distribute.insert(keypts_to_distribute.end(), keypts_in_cell.begin(), keypts_in_cell.end());
                }
            }
        }

        std::vector<cv::KeyPoint>& keypts_at_level = all_keypts.at(level);

        // Distribute keypoints via tree
        keypts_at_level = distribute_keypoints(keypts_to_distribute, min_border_x, max_border_x, min_border_y, max_border_y, scale_factor);
        SPDLOG_TRACE("keypts_at_level {} filtered={} raw={}", level, keypts_at_level.size(), keypts_to_distribute.size());

        // Keypoint size is patch size modified by the scale factor
        const unsigned int scaled_patch_size = orb_impl_.fast_patch_size_ * scale_factor;

        for (auto& keypt : keypts_at_level) {
            // Translation correction (scale will be corrected after ORB description)
            keypt.pt.x += min_border_x;
            keypt.pt.y += min_border_y;
            // Set the other information
            keypt.octave = level;
            keypt.size = scaled_patch_size;
        }

        compute_orientation(image_pyramid_.at(level), all_keypts.at(level));
    }
}

std::vector<cv::KeyPoint> orb_extractor::distribute_keypoints(const std::vector<cv::KeyPoint>& keypts_to_distribute,
                                                              const int min_x, const int max_x, const int min_y, const int max_y,
                                                              const float scale_factor) const {
    double scaled_min_area_sqrt = min_area_sqrt_ / scale_factor;
    unsigned int num_x_grid = std::ceil((max_x - min_x) / scaled_min_area_sqrt);
    unsigned int num_y_grid = std::ceil((max_y - min_y) / scaled_min_area_sqrt);
    double delta_x = static_cast<double>(max_x - min_x) / num_x_grid;
    double delta_y = static_cast<double>(max_y - min_y) / num_y_grid;
    std::vector<cv::KeyPoint> result_keypts;
    result_keypts.reserve(num_x_grid * num_y_grid);
    std::unordered_map<unsigned int, std::pair<cv::KeyPoint, double>> keypt_response_map;
    std::vector<std::vector<cv::KeyPoint>> keypts_on_grid(num_x_grid * num_y_grid);

    for (const auto& keypt : keypts_to_distribute) {
        const unsigned int ix = keypt.pt.x / delta_x;
        const unsigned int iy = keypt.pt.y / delta_y;
        const unsigned int idx = ix + iy * num_x_grid;
        keypts_on_grid[idx].push_back(keypt);
    }

    for (unsigned int i = 0; i < keypts_on_grid.size(); ++i) {
        auto& keypts = keypts_on_grid[i];
        if (keypts.empty()) {
            continue;
        }
        auto& selected_keypt = keypts.at(0);
        double max_response = selected_keypt.response;

        for (unsigned int k = 1; k < keypts.size(); ++k) {
            const auto& keypt = keypts[k];
            if (keypt.response > max_response) {
                selected_keypt = keypt;
                max_response = keypt.response;
            }
        }

        result_keypts.push_back(selected_keypt);
    }

    return result_keypts;
}

void orb_extractor::compute_orientation(const cv::Mat& image, std::vector<cv::KeyPoint>& keypts) const {
    for (auto& keypt : keypts) {
        keypt.angle = ic_angle(image, keypt.pt);
    }
}

void orb_extractor::correct_keypoint_scale(std::vector<cv::KeyPoint>& keypts_at_level, const unsigned int level) const {
    if (level == 0) {
        return;
    }
    const float scale_at_level = orb_params_->scale_factors_.at(level);
    for (auto& keypt_at_level : keypts_at_level) {
        keypt_at_level.pt *= scale_at_level;
    }
}

float orb_extractor::ic_angle(const cv::Mat& image, const cv::Point2f& point) const {
    return orb_impl_.ic_angle(image, point);
}

void orb_extractor::compute_orb_descriptor(const cv::KeyPoint& keypt, const cv::Mat& image, uchar* desc) const {
    orb_impl_.compute_orb_descriptor(keypt, image, desc);
}

void orb_extractor::extract_binary_descriptor(const cv::Mat& image, const cv::Mat& image_mask,
                                              std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors) {
    assert(image.type() == CV_8UC1);

    std::vector<std::vector<cv::KeyPoint>> all_keypts;

    // select mask to use
    if (!image_mask.empty()) {
        assert(image_mask.type() == CV_8UC1);
        compute_fast_keypoints(all_keypts, image_mask);
    }
    else if (!rect_mask_.empty()) {
        assert(rect_mask_.type() == CV_8UC1);
        compute_fast_keypoints(all_keypts, rect_mask_);
    }
    else {
        compute_fast_keypoints(all_keypts, cv::Mat());
    }

    cv::Mat descriptors;

    unsigned int num_keypts = 0;
    for (unsigned int level = 0; level < orb_params_->num_levels_; ++level) {
        num_keypts += all_keypts.at(level).size();
    }
    if (num_keypts == 0) {
        out_descriptors.release();
    }
    else {
        out_descriptors.create(num_keypts, 32, CV_8U);
        descriptors = out_descriptors.getMat();
    }

    keypts.clear();
    keypts.reserve(num_keypts);

    unsigned int offset = 0;
    std::vector<unsigned int> offsets;
    offsets.push_back(0);
    for (unsigned int level = 0; level < orb_params_->num_levels_ - 1; ++level) {
        offset += all_keypts.at(level).size();
        offsets.push_back(offset);
    }

#if defined(USE_OPENMP) and !defined(USE_CUDA_EFFICIENT_DESCRIPTORS)
#pragma omp parallel for schedule(dynamic)
#endif
    for (unsigned int level = 0; level < orb_params_->num_levels_; ++level) {
        auto& keypts_at_level = all_keypts.at(level);
        const auto num_keypts_at_level = keypts_at_level.size();

        if (num_keypts_at_level == 0) {
            continue;
        }

        cv::Mat blurred_image;
        cv::GaussianBlur(image_pyramid_.at(level), blurred_image, cv::Size(7, 7), 2, 2, cv::BORDER_REFLECT_101);

        cv::Mat descriptors_at_level = descriptors.rowRange(offsets[level], offsets[level] + num_keypts_at_level);
        descriptors_at_level = cv::Mat::zeros(num_keypts_at_level, 32, CV_8UC1);

        // To enable parallelization, set the environment variable OMP_MAX_ACTIVE_LEVELS to 2.
        if (desc_type_ == feature::descriptor_type::ORB) {
#ifdef USE_OPENMP
#pragma omp parallel for schedule(static)
#endif
            for (unsigned int i = 0; i < keypts_at_level.size(); ++i) {
                compute_orb_descriptor(keypts_at_level[i], blurred_image, descriptors_at_level.ptr(i));
            }
        }
        else if (desc_type_ == feature::descriptor_type::HASH_SIFT) {
#ifdef USE_CUDA_EFFICIENT_DESCRIPTORS
            hash_sift_->compute(blurred_image, keypts_at_level, descriptors_at_level);
#else
            throw std::runtime_error("cuda_efficient_features is not available");
#endif
        }
        else {
            throw std::runtime_error("Invalid descriptor_type");
        }

        correct_keypoint_scale(keypts_at_level, level);
    }

    // Collect keypoints for every scale
    for (unsigned int level = 0; level < orb_params_->num_levels_; ++level) {
        auto& keypts_at_level = all_keypts.at(level);
        keypts.insert(keypts.end(), keypts_at_level.begin(), keypts_at_level.end());
    }
}

std::vector<int> orb_extractor::compute_liftfeat_level_quotas(const orb_params* orb_params,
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

#ifdef ONNXRUNTIME_ENABLED
void orb_extractor::extract_liftfeat(const cv::Mat& image, const cv::Mat& image_mask,
                                     std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors) {
    if (!liftfeat_extractor_) {
        spdlog::warn("LiftFeat extractor is not initialized. No keypoints will be extracted.");
        keypts.clear();
        out_descriptors.release();
        return;
    }

    const auto level_quotas = compute_liftfeat_level_quotas(
        orb_params_, liftfeat_params_.max_keypoints_, liftfeat_params_.allocate_by_level_);
    std::vector<std::vector<cv::KeyPoint>> lift_keypts(orb_params_->num_levels_);
    std::vector<cv::Mat> all_descs;
    all_descs.reserve(orb_params_->num_levels_);

    for (unsigned int level = 0; level < orb_params_->num_levels_; ++level) {
        if (level_quotas.at(level) <= 0) {
            continue;
        }
        // image_pyramid_.at(level) is already scaled by 1 / scale_factors_.at(level) in compute_image_pyramid()
        cv::Mat descs_at_level;
        liftfeat_extractor_->extract(image_pyramid_.at(level), image_mask, lift_keypts[level], descs_at_level, level_quotas.at(level));
        if (!lift_keypts[level].empty() && !descs_at_level.empty()) {
            all_descs.push_back(std::move(descs_at_level));
        }
        else {
            lift_keypts[level].clear();
        }
    }

    // Merge keypoints and descriptors across levels
    keypts.clear();
    unsigned int num_keypts = 0;
    for (unsigned int level = 0; level < orb_params_->num_levels_; ++level) {
        // Scale coordinates back to base image size and set pyramid level
        const float scale_at_level = orb_params_->scale_factors_.at(level);
        for (auto& kp : lift_keypts[level]) {
            kp.pt.x *= scale_at_level;
            kp.pt.y *= scale_at_level;
            kp.octave = level;
            kp.size *= scale_at_level;
        }
        keypts.insert(keypts.end(), lift_keypts[level].begin(), lift_keypts[level].end());
        num_keypts += lift_keypts[level].size();
    }

    if (num_keypts == 0 || all_descs.empty()) {
        out_descriptors.release();
    }
    else {
        cv::vconcat(all_descs, out_descriptors);
    }
}
#endif

} // namespace feature
} // namespace stella_vslam
