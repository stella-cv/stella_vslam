#include "stella_vslam/match/scale_distance_filter.h"
#include "stella_vslam/data/landmark.h"

#include <cmath>
#include <spdlog/spdlog.h>

namespace stella_vslam {
namespace match {

scale_distance_filter::scale_distance_filter(const bool enabled, const float margin_far, const float margin_near)
    : enabled_(enabled) {
    if (!std::isfinite(margin_far) || margin_far <= 0.0f) {
        spdlog::warn("System: invalid dist_margin_far ({}), falling back to 1.3", margin_far);
        margin_far_ = 1.3f;
    }
    else {
        margin_far_ = margin_far;
    }

    if (!std::isfinite(margin_near) || margin_near <= 0.0f) {
        spdlog::warn("System: invalid dist_margin_near ({}), falling back to 1.0 / dist_margin_far", margin_near);
        margin_near_ = 1.0f / margin_far_;
    }
    else {
        margin_near_ = margin_near;
    }
}

scale_distance_filter scale_distance_filter::from_yaml(const YAML::Node& yaml_node) {
    if (!yaml_node || !yaml_node.IsMap()) {
        return scale_distance_filter();
    }

    const bool enabled = yaml_node["enable_scale_distance_filter"].as<bool>(true);
    float margin_far = yaml_node["dist_margin_far"].as<float>(1.3f);
    if (!std::isfinite(margin_far) || margin_far <= 0.0f) {
        spdlog::warn("System: invalid dist_margin_far ({}), falling back to 1.3", margin_far);
        margin_far = 1.3f;
    }

    float margin_near = 1.0f / margin_far;
    if (yaml_node["dist_margin_near"] && !yaml_node["dist_margin_near"].IsNull()) {
        margin_near = yaml_node["dist_margin_near"].as<float>();
        if (!std::isfinite(margin_near) || margin_near <= 0.0f) {
            spdlog::warn("System: invalid dist_margin_near ({}), falling back to 1.0 / dist_margin_far", margin_near);
            margin_near = 1.0f / margin_far;
        }
    }

    return scale_distance_filter(enabled, margin_far, margin_near);
}

scale_distance_filter::result scale_distance_filter::check(const data::landmark& lm, const float cam_to_lm_dist) const {
    if (!enabled_) {
        return result::ok;
    }
    if (lm.is_inside_in_orb_scale(cam_to_lm_dist, margin_far_, margin_near_)) {
        return result::ok;
    }
    return (cam_to_lm_dist < margin_near_ * lm.get_min_valid_distance())
               ? result::too_near
               : result::too_far;
}

} // namespace match
} // namespace stella_vslam
