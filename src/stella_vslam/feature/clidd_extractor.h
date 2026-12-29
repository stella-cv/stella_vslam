#ifndef STELLA_VSLAM_FEATURE_CLIDD_EXTRACTOR_H
#define STELLA_VSLAM_FEATURE_CLIDD_EXTRACTOR_H

#include "stella_vslam/feature/extractor_base.h"

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#ifdef ONNXRUNTIME_ENABLED
#include <onnxruntime_cxx_api.h>
#endif

namespace stella_vslam {
namespace feature {

struct clidd_params {
    clidd_params() = default;
    explicit clidd_params(const std::string& model_path,
                          float score_thresh = -5.0f,
                          int max_keypoints = 1024,
                          bool allocate_by_level = false)
        : model_path_(model_path),
          score_thresh_(score_thresh),
          max_keypoints_(max_keypoints),
          allocate_by_level_(allocate_by_level) {}

    std::string model_path_;
    //! Minimum keypoint score (unnormalized real value, can be negative; default -5.0 matches upstream CLIDD)
    float score_thresh_ = -5.0f;
    int max_keypoints_ = 1024;
    bool allocate_by_level_ = false;

    static clidd_params from_yaml(const YAML::Node& preprocessing_yaml);
};

class clidd_extractor : public extractor_base {
public:
    clidd_extractor() = delete;

    //! Constructor
    clidd_extractor(const orb_params* orb_params,
                    const std::vector<std::vector<float>>& mask_rects,
                    const clidd_params& params);

    ~clidd_extractor() override = default;

    //! Extract keypoints and descriptors (not thread-safe on a shared instance)
    void extract(const cv::_InputArray& in_image, const cv::_InputArray& in_image_mask,
                 std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors) override;

    descriptor_type get_descriptor_type() const override {
        return descriptor_type::CLIDD;
    }

    bool prefers_rgb() const override {
        return true;
    }

private:
    clidd_params params_;

#ifdef ONNXRUNTIME_ENABLED
    int extract_single_level(const cv::Mat& image, const cv::Mat& image_mask,
                             std::vector<cv::KeyPoint>& keypts, cv::Mat& descriptors,
                             int max_keypoints);

    Ort::Env env_;
    std::unique_ptr<Ort::Session> session_;
    Ort::MemoryInfo memory_info_;

    //! Cached default mask buffer to avoid per-frame allocations when unmasked
    cv::Mat cached_default_mask_;
#endif
};

} // namespace feature
} // namespace stella_vslam

#endif // STELLA_VSLAM_FEATURE_CLIDD_EXTRACTOR_H
