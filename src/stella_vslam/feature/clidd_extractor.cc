#include "stella_vslam/feature/clidd_extractor.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include <spdlog/spdlog.h>

namespace stella_vslam {
namespace feature {

clidd_params clidd_params::from_yaml(const YAML::Node& preprocessing_yaml) {
    clidd_params params;
    params.model_path_ = "clidd_l64_fp16.onnx";
    if (!preprocessing_yaml || !preprocessing_yaml.IsMap()) {
        return params;
    }

    params.model_path_ = preprocessing_yaml["onnx_model_path"].as<std::string>("clidd_l64_fp16.onnx");
    params.score_thresh_ = preprocessing_yaml["clidd_score_thresh"].as<float>(-5.0f);
    if (!std::isfinite(params.score_thresh_)) {
        spdlog::warn("Preprocessing: non-finite clidd_score_thresh, falling back to -5.0");
        params.score_thresh_ = -5.0f;
    }
    params.max_keypoints_ = preprocessing_yaml["clidd_max_keypoints"].as<int>(1024);
    if (params.max_keypoints_ < 1) {
        spdlog::warn("Preprocessing: invalid clidd_max_keypoints ({}), falling back to 1024", params.max_keypoints_);
        params.max_keypoints_ = 1024;
    }
    params.allocate_by_level_ = preprocessing_yaml["clidd_allocate_by_level"].as<bool>(false);
    return params;
}

clidd_extractor::clidd_extractor(const orb_params* orb_params,
                                 const std::vector<std::vector<float>>& mask_rects,
                                 const clidd_params& params)
    : extractor_base(orb_params, mask_rects),
      params_(params)
#ifdef ONNXRUNTIME_ENABLED
      ,
      env_(ORT_LOGGING_LEVEL_WARNING, "CLIDD"),
      memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
#endif
{
#ifdef ONNXRUNTIME_ENABLED
    if (params_.model_path_.empty()) {
        spdlog::warn("CLIDD is selected but onnx_model_path is empty.");
        return;
    }

    Ort::SessionOptions session_opts;
    session_opts.SetIntraOpNumThreads(1);
    session_opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

    try {
        OrtCUDAProviderOptions cuda_opts{};
        cuda_opts.device_id = 0;
        cuda_opts.cudnn_conv_algo_search = OrtCudnnConvAlgoSearchExhaustive;
        session_opts.AppendExecutionProvider_CUDA(cuda_opts);
        spdlog::info("CLIDD: CUDA Execution Provider enabled");
    }
    catch (const std::exception& e) {
        spdlog::warn("CLIDD: CUDA Execution Provider not available, falling back to CPU: {}", e.what());
    }

    try {
        session_ = std::make_unique<Ort::Session>(env_, params_.model_path_.c_str(), session_opts);
        spdlog::info("CLIDD model loaded: {} (score_thresh={}, max_keypoints={})",
                     params_.model_path_, params_.score_thresh_, params_.max_keypoints_);
    }
    catch (const std::exception& e) {
        spdlog::warn("Failed to initialize CLIDD extractor: {}", e.what());
    }
#else
    spdlog::warn("CLIDD is selected but ONNX Runtime is not available.");
#endif
}

void clidd_extractor::extract(const cv::_InputArray& in_image, const cv::_InputArray& in_image_mask,
                              std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors) {
    if (in_image.empty()) {
        keypts.clear();
        out_descriptors.release();
        return;
    }

    const cv::Mat image = in_image.getMat();
    compute_image_pyramid(image);

    if (!mask_is_initialized_ && !mask_rects_.empty()) {
        create_rectangle_mask(image.cols, image.rows);
        mask_is_initialized_ = true;
    }

#ifdef ONNXRUNTIME_ENABLED
    if (!session_) {
        spdlog::warn("CLIDD extractor is not initialized. No keypoints will be extracted.");
        keypts.clear();
        out_descriptors.release();
        return;
    }

    const cv::Mat image_mask = in_image_mask.empty() ? cv::Mat() : in_image_mask.getMat();
    cv::Mat normalized_mask;
    if (!image_mask.empty()) {
        if (image_mask.depth() != CV_8U) {
            spdlog::warn("CLIDD: unsupported image_mask depth ({}), ignoring image_mask", image_mask.depth());
        }
        else if (image_mask.channels() == 1) {
            normalized_mask = image_mask;
        }
        else if (image_mask.channels() == 3) {
            cv::cvtColor(image_mask, normalized_mask, cv::COLOR_BGR2GRAY);
        }
        else if (image_mask.channels() == 4) {
            cv::cvtColor(image_mask, normalized_mask, cv::COLOR_BGRA2GRAY);
        }
        else {
            spdlog::warn("CLIDD: unsupported image_mask channels ({}), ignoring image_mask", image_mask.channels());
        }
    }

    cv::Mat combined_mask;
    if (!normalized_mask.empty() && !rect_mask_.empty()) {
        if (normalized_mask.size() != rect_mask_.size()) {
            cv::Mat resized_mask;
            cv::resize(normalized_mask, resized_mask, rect_mask_.size(), 0, 0, cv::INTER_NEAREST);
            cv::bitwise_and(resized_mask, rect_mask_, combined_mask);
        }
        else {
            cv::bitwise_and(normalized_mask, rect_mask_, combined_mask);
        }
    }
    else if (!normalized_mask.empty()) {
        combined_mask = normalized_mask;
    }
    else if (!rect_mask_.empty()) {
        combined_mask = rect_mask_;
    }

    const auto level_quotas = compute_level_quotas(
        orb_params_, params_.max_keypoints_, params_.allocate_by_level_);
    std::vector<std::vector<cv::KeyPoint>> clidd_keypts(orb_params_->num_levels_);
    std::vector<cv::Mat> all_descs;
    all_descs.reserve(orb_params_->num_levels_);

    for (unsigned int level = 0; level < orb_params_->num_levels_; ++level) {
        if (level_quotas.at(level) <= 0) {
            continue;
        }
        cv::Mat descs_at_level;
        extract_single_level(image_pyramid_.at(level), combined_mask, clidd_keypts[level], descs_at_level, level_quotas.at(level));
        if (!clidd_keypts[level].empty() && !descs_at_level.empty()) {
            all_descs.push_back(std::move(descs_at_level));
        }
        else {
            clidd_keypts[level].clear();
        }
    }

    keypts.clear();
    unsigned int num_keypts = 0;
    const float max_x = static_cast<float>(image_pyramid_.at(0).cols - 1);
    const float max_y = static_cast<float>(image_pyramid_.at(0).rows - 1);
    for (unsigned int level = 0; level < orb_params_->num_levels_; ++level) {
        const float scale_at_level = orb_params_->scale_factors_.at(level);
        for (auto& kp : clidd_keypts[level]) {
            kp.pt.x = std::max(0.0f, std::min(kp.pt.x * scale_at_level, max_x));
            kp.pt.y = std::max(0.0f, std::min(kp.pt.y * scale_at_level, max_y));
            kp.octave = level;
            kp.size *= scale_at_level;
        }
        keypts.insert(keypts.end(), clidd_keypts[level].begin(), clidd_keypts[level].end());
        num_keypts += clidd_keypts[level].size();
    }

    if (num_keypts == 0 || all_descs.empty()) {
        out_descriptors.release();
    }
    else {
        cv::vconcat(all_descs, out_descriptors);
    }
#else
    (void)in_image_mask;
    spdlog::warn("CLIDD is selected but ONNX Runtime is not available. No keypoints will be extracted.");
    keypts.clear();
    out_descriptors.release();
#endif
}

#ifdef ONNXRUNTIME_ENABLED
int clidd_extractor::extract_single_level(const cv::Mat& image,
                                          const cv::Mat& image_mask,
                                          std::vector<cv::KeyPoint>& keypts,
                                          cv::Mat& descriptors,
                                          const int max_keypoints) {
    if (image.empty() || max_keypoints <= 0) {
        keypts.clear();
        descriptors.release();
        return 0;
    }
    if (image.depth() != CV_8U) {
        spdlog::warn("CLIDD: unsupported image depth ({}), expected CV_8U", image.depth());
        keypts.clear();
        descriptors.release();
        return 0;
    }

    const int H = image.rows;
    const int W = image.cols;
    const int new_H = (H / 32) * 32;
    const int new_W = (W / 32) * 32;

    if (new_H == 0 || new_W == 0) {
        keypts.clear();
        descriptors.release();
        return 0;
    }

    // Prepare contiguous RGB CV_8UC3 image at multiple-of-32 resolution
    cv::Mat rgb_image;
    if (image.channels() == 1) {
        cv::cvtColor(image, rgb_image, cv::COLOR_GRAY2RGB);
    }
    else if (image.channels() == 3) {
        rgb_image = image;
    }
    else if (image.channels() == 4) {
        cv::cvtColor(image, rgb_image, cv::COLOR_RGBA2RGB);
    }
    else {
        spdlog::warn("CLIDD: unsupported image channels ({})", image.channels());
        keypts.clear();
        descriptors.release();
        return 0;
    }

    cv::Mat resized_rgb;
    if (H != new_H || W != new_W) {
        cv::resize(rgb_image, resized_rgb, cv::Size(new_W, new_H), 0, 0, cv::INTER_LINEAR);
    }
    else {
        resized_rgb = rgb_image;
    }
    if (!resized_rgb.isContinuous()) {
        resized_rgb = resized_rgb.clone();
    }

    // Prepare contiguous CV_8UC1 mask with 4-pixel border suppressed
    cv::Mat mask_mat;
    if (!image_mask.empty()) {
        if (image_mask.rows != new_H || image_mask.cols != new_W) {
            cv::resize(image_mask, mask_mat, cv::Size(new_W, new_H), 0, 0, cv::INTER_NEAREST);
        }
        else {
            mask_mat = image_mask.clone();
        }
        mask_mat.rowRange(0, 4).setTo(0);
        mask_mat.rowRange(new_H - 4, new_H).setTo(0);
        mask_mat.colRange(0, 4).setTo(0);
        mask_mat.colRange(new_W - 4, new_W).setTo(0);
    }
    else {
        if (cached_default_mask_.rows != new_H || cached_default_mask_.cols != new_W) {
            cached_default_mask_ = cv::Mat(new_H, new_W, CV_8UC1, cv::Scalar(255));
            cached_default_mask_.rowRange(0, 4).setTo(0);
            cached_default_mask_.rowRange(new_H - 4, new_H).setTo(0);
            cached_default_mask_.colRange(0, 4).setTo(0);
            cached_default_mask_.colRange(new_W - 4, new_W).setTo(0);
        }
        mask_mat = cached_default_mask_;
    }
    if (!mask_mat.isContinuous()) {
        mask_mat = mask_mat.clone();
    }

    // Clamp top_k to the number of 8x8 cells in the graph
    const int64_t max_cells = static_cast<int64_t>(new_H / 8) * static_cast<int64_t>(new_W / 8);
    int64_t k_val = std::min<int64_t>(max_keypoints, max_cells);
    if (k_val <= 0) {
        keypts.clear();
        descriptors.release();
        return 0;
    }
    float thr_val = params_.score_thresh_;

    const std::vector<int64_t> img_shape = {1, new_H, new_W, 3};
    const std::vector<int64_t> mask_shape = {1, new_H, new_W};
    const std::vector<int64_t> scalar_shape = {1};

    std::vector<Ort::Value> input_tensors;
    input_tensors.reserve(4);
    input_tensors.push_back(Ort::Value::CreateTensor<uint8_t>(
        memory_info_, resized_rgb.data, static_cast<size_t>(new_H) * static_cast<size_t>(new_W) * 3,
        img_shape.data(), img_shape.size()));
    input_tensors.push_back(Ort::Value::CreateTensor<uint8_t>(
        memory_info_, mask_mat.data, static_cast<size_t>(new_H) * static_cast<size_t>(new_W),
        mask_shape.data(), mask_shape.size()));
    input_tensors.push_back(Ort::Value::CreateTensor<int64_t>(
        memory_info_, &k_val, 1, scalar_shape.data(), scalar_shape.size()));
    input_tensors.push_back(Ort::Value::CreateTensor<float>(
        memory_info_, &thr_val, 1, scalar_shape.data(), scalar_shape.size()));

    static const char* input_names[] = {"image", "mask", "top_k", "score_thresh"};
    static const char* output_names[] = {"keypoints", "scores", "descriptors"};

    std::vector<Ort::Value> output_tensors;
    try {
        output_tensors = session_->Run(
            Ort::RunOptions{nullptr},
            input_names, input_tensors.data(), input_tensors.size(),
            output_names, 3);
    }
    catch (const std::exception& e) {
        spdlog::warn("CLIDD: inference failed: {}", e.what());
        keypts.clear();
        descriptors.release();
        return 0;
    }

    if (output_tensors.size() < 3) {
        spdlog::warn("CLIDD: unexpected number of output tensors ({})", output_tensors.size());
        keypts.clear();
        descriptors.release();
        return 0;
    }

    const auto kpts_shape = output_tensors[0].GetTensorTypeAndShapeInfo().GetShape();
    const auto scores_shape = output_tensors[1].GetTensorTypeAndShapeInfo().GetShape();
    const auto desc_shape = output_tensors[2].GetTensorTypeAndShapeInfo().GetShape();
    if (kpts_shape.size() < 3 || kpts_shape[2] < 2 || scores_shape.size() < 2 || desc_shape.size() < 3 || desc_shape[2] <= 0) {
        spdlog::warn("CLIDD: unexpected output tensor shapes");
        keypts.clear();
        descriptors.release();
        return 0;
    }

    const int64_t num_out = std::min({k_val, kpts_shape[1], scores_shape[1], desc_shape[1]});
    const int desc_dim = static_cast<int>(desc_shape[2]);
    if (num_out <= 0) {
        keypts.clear();
        descriptors.release();
        return 0;
    }

    const float* kpts_ptr = output_tensors[0].GetTensorData<float>();
    const float* scores_ptr = output_tensors[1].GetTensorData<float>();
    const float* descs_ptr = output_tensors[2].GetTensorData<float>();

    // Scores are sorted descending; padded entries have score -1e4 <= score_thresh_
    int num_valid = 0;
    for (int i = 0; i < static_cast<int>(num_out); ++i) {
        if (!std::isfinite(scores_ptr[i]) || scores_ptr[i] <= params_.score_thresh_) {
            break;
        }
        ++num_valid;
    }

    keypts.clear();
    if (num_valid == 0) {
        descriptors.release();
        return 0;
    }

    const float inv_scale_x = static_cast<float>(W) / static_cast<float>(new_W);
    const float inv_scale_y = static_cast<float>(H) / static_cast<float>(new_H);
    const float max_x = static_cast<float>(W - 1);
    const float max_y = static_cast<float>(H - 1);

    keypts.reserve(num_valid);
    std::vector<int> valid_indices;
    valid_indices.reserve(num_valid);
    for (int i = 0; i < num_valid; ++i) {
        const float raw_x = kpts_ptr[2 * i] * inv_scale_x;
        const float raw_y = kpts_ptr[2 * i + 1] * inv_scale_y;
        if (!std::isfinite(raw_x) || !std::isfinite(raw_y)) {
            continue;
        }
        const float x = std::max(0.0f, std::min(raw_x, max_x));
        const float y = std::max(0.0f, std::min(raw_y, max_y));
        keypts.emplace_back(x, y, 31.0f, 0.0f, scores_ptr[i], 0);
        valid_indices.push_back(i);
    }

    if (valid_indices.empty()) {
        descriptors.release();
        return 0;
    }

    if (static_cast<int>(valid_indices.size()) == num_valid) {
        cv::Mat(num_valid, desc_dim, CV_32F, const_cast<float*>(descs_ptr)).copyTo(descriptors);
    }
    else {
        cv::Mat filtered_descs(static_cast<int>(valid_indices.size()), desc_dim, CV_32F);
        for (size_t row = 0; row < valid_indices.size(); ++row) {
            std::memcpy(filtered_descs.ptr<float>(static_cast<int>(row)),
                        descs_ptr + static_cast<size_t>(valid_indices[row]) * static_cast<size_t>(desc_dim),
                        static_cast<size_t>(desc_dim) * sizeof(float));
        }
        filtered_descs.copyTo(descriptors);
    }

    return static_cast<int>(keypts.size());
}
#endif

} // namespace feature
} // namespace stella_vslam
