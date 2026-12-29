#ifndef STELLA_VSLAM_FEATURE_ORB_EXTRACTOR_H
#define STELLA_VSLAM_FEATURE_ORB_EXTRACTOR_H

#include "stella_vslam/feature/orb_params.h"
#include "stella_vslam/feature/orb_impl.h"

#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>

#ifdef USE_CUDA_EFFICIENT_DESCRIPTORS
#include <cuda_efficient_descriptors.h>
#endif

#ifdef ONNXRUNTIME_ENABLED
#include "stella_vslam/feature/liftfeat_extractor.h"
#endif

namespace stella_vslam {
namespace feature {

enum class descriptor_type {
    ORB,
    HASH_SIFT,
    LIFTFEAT
};

inline descriptor_type descriptor_type_from_string(const std::string& desc_type_str) {
    if (desc_type_str == "ORB") {
        return descriptor_type::ORB;
    }
    else if (desc_type_str == "HASH_SIFT" || desc_type_str == "HashSIFT") {
        return descriptor_type::HASH_SIFT;
    }
    else if (desc_type_str == "LIFTFEAT" || desc_type_str == "LiftFeat") {
        return descriptor_type::LIFTFEAT;
    }
    else {
        throw std::runtime_error("Invalid descriptor_type");
    }
}

inline std::string descriptor_type_to_string(descriptor_type desc_type) {
    if (desc_type == descriptor_type::ORB) {
        return "ORB";
    }
    else if (desc_type == descriptor_type::HASH_SIFT) {
        return "HashSIFT";
    }
    else if (desc_type == descriptor_type::LIFTFEAT) {
        return "LIFTFEAT";
    }
    else {
        throw std::runtime_error("Invalid descriptor_type");
    }
}

struct liftfeat_params {
    liftfeat_params() = default;
    explicit liftfeat_params(const std::string& model_path,
                             int nms_radius = 0,
                             float conf_thresh = 0.015f,
                             int max_keypoints = 4096,
                             bool allocate_by_level = false)
        : model_path_(model_path),
          nms_radius_(nms_radius),
          conf_thresh_(conf_thresh),
          max_keypoints_(max_keypoints),
          allocate_by_level_(allocate_by_level) {}

    std::string model_path_;
    int nms_radius_ = 0;
    float conf_thresh_ = 0.015f;
    int max_keypoints_ = 4096;
    bool allocate_by_level_ = false;

    static liftfeat_params from_yaml(const YAML::Node& preprocessing_yaml);
};

class orb_extractor {
public:
    orb_extractor() = delete;

    //! Constructor
    orb_extractor(const orb_params* orb_params,
                  const unsigned int min_area,
                  const descriptor_type desc_type = descriptor_type::ORB,
                  const std::vector<std::vector<float>>& mask_rects = {},
                  const std::string& onnx_model_path = "");

    //! Constructor with explicit LiftFeat parameters
    orb_extractor(const orb_params* orb_params,
                  const unsigned int min_area,
                  const descriptor_type desc_type,
                  const std::vector<std::vector<float>>& mask_rects,
                  const liftfeat_params& liftfeat_params);

    //! Destructor
    virtual ~orb_extractor() = default;

    //! Extract keypoints and each descriptor of them
    void extract(const cv::_InputArray& in_image, const cv::_InputArray& in_image_mask,
                 std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors);

    //! Compute per-level LiftFeat keypoint quotas
    static std::vector<int> compute_liftfeat_level_quotas(const orb_params* orb_params,
                                                          int max_keypoints,
                                                          bool allocate_by_level);

    //! parameters for ORB extraction
    const orb_params* orb_params_;

    //! A vector of keypoint area represents mask area
    //! Each areas are denoted as form of [x_min / cols, x_max / cols, y_min / rows, y_max / rows]
    std::vector<std::vector<float>> mask_rects_;

    //! Image pyramid
    std::vector<cv::Mat> image_pyramid_;

private:
    //! Calculate scale factors and sigmas
    void calc_scale_factors();

    //! Create a mask matrix that constructed by rectangles
    void create_rectangle_mask(const unsigned int cols, const unsigned int rows);

    //! Compute image pyramid
    void compute_image_pyramid(const cv::Mat& image);

    //! Compute fast keypoints for cells in each image pyramid
    void compute_fast_keypoints(std::vector<std::vector<cv::KeyPoint>>& all_keypts, const cv::Mat& mask) const;

    //! Pick computed keypoints on the image uniformly
    std::vector<cv::KeyPoint> distribute_keypoints(const std::vector<cv::KeyPoint>& keypts_to_distribute,
                                                   const int min_x, const int max_x, const int min_y, const int max_y,
                                                   const float scale_factor) const;

    //! Compute orientation for each keypoint
    void compute_orientation(const cv::Mat& image, std::vector<cv::KeyPoint>& keypts) const;

    //! Correct keypoint's position to comply with the scale
    void correct_keypoint_scale(std::vector<cv::KeyPoint>& keypts_at_level, const unsigned int level) const;

    //! Compute the gradient direction of pixel intensity in a circle around the point
    float ic_angle(const cv::Mat& image, const cv::Point2f& point) const;

    //! Compute orb descriptor of a keypoint
    void compute_orb_descriptor(const cv::KeyPoint& keypt, const cv::Mat& image, uchar* desc) const;

    //! Extract keypoints and descriptors for ORB / HashSIFT
    void extract_binary_descriptor(const cv::Mat& image_mask,
                                   std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors);

    //! Extract keypoints and descriptors for LiftFeat
    void extract_liftfeat(const cv::Mat& image_mask,
                          std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors);

    //! Area of node occupied by one feature point
    unsigned int min_area_sqrt_;

    //! size of maximum ORB patch radius
    static constexpr unsigned int orb_patch_radius_ = 19;

    //! rectangle mask has been already initialized or not
    bool mask_is_initialized_ = false;
    cv::Mat rect_mask_;

    descriptor_type desc_type_;

    //! feature descriptor implementations
    orb_impl orb_impl_;
#ifdef USE_CUDA_EFFICIENT_DESCRIPTORS
    cv::Ptr<cv::cuda::HashSIFT> hash_sift_;
#endif

    liftfeat_params liftfeat_params_;
#ifdef ONNXRUNTIME_ENABLED
    std::unique_ptr<liftfeat_extractor> liftfeat_extractor_;
#endif
};

} // namespace feature
} // namespace stella_vslam

#endif // STELLA_VSLAM_FEATURE_ORB_EXTRACTOR_H
