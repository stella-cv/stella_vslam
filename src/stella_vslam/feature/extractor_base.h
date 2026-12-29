#ifndef STELLA_VSLAM_FEATURE_EXTRACTOR_BASE_H
#define STELLA_VSLAM_FEATURE_EXTRACTOR_BASE_H

#include "stella_vslam/feature/orb_params.h"

#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>

namespace stella_vslam {
namespace feature {

enum class descriptor_type {
    ORB,
    HASH_SIFT,
    LIFTFEAT,
    CLIDD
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
    else if (desc_type_str == "CLIDD" || desc_type_str == "clidd") {
        return descriptor_type::CLIDD;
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
    else if (desc_type == descriptor_type::CLIDD) {
        return "CLIDD";
    }
    else {
        throw std::runtime_error("Invalid descriptor_type");
    }
}

class extractor_base {
public:
    extractor_base() = delete;

    extractor_base(const orb_params* orb_params,
                   const std::vector<std::vector<float>>& mask_rects = {});

    virtual ~extractor_base() = default;

    //! Extract keypoints and descriptors
    virtual void extract(const cv::_InputArray& in_image, const cv::_InputArray& in_image_mask,
                         std::vector<cv::KeyPoint>& keypts, const cv::_OutputArray& out_descriptors)
        = 0;

    //! Get descriptor type
    virtual descriptor_type get_descriptor_type() const = 0;

    //! Whether this extractor prefers 3-channel RGB input over grayscale
    virtual bool prefers_rgb() const {
        return false;
    }

    //! Compute per-level keypoint quotas
    static std::vector<int> compute_level_quotas(const orb_params* orb_params,
                                                 int max_keypoints,
                                                 bool allocate_by_level);

    //! Parameters for pyramid scale levels
    const orb_params* orb_params_;

    //! Normalized mask rectangles: [x_min / cols, x_max / cols, y_min / rows, y_max / rows]
    std::vector<std::vector<float>> mask_rects_;

    //! Image pyramid
    std::vector<cv::Mat> image_pyramid_;

protected:
    //! Create a mask matrix constructed from mask_rects_
    void create_rectangle_mask(const unsigned int cols, const unsigned int rows);

    //! Compute image pyramid
    void compute_image_pyramid(const cv::Mat& image);

    //! Whether rect_mask_ has been initialized
    bool mask_is_initialized_ = false;
    cv::Mat rect_mask_;
};

} // namespace feature
} // namespace stella_vslam

#endif // STELLA_VSLAM_FEATURE_EXTRACTOR_BASE_H
