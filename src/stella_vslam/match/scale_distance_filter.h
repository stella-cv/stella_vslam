#ifndef STELLA_VSLAM_MATCH_SCALE_DISTANCE_FILTER_H
#define STELLA_VSLAM_MATCH_SCALE_DISTANCE_FILTER_H

#include <yaml-cpp/yaml.h>

namespace stella_vslam {

namespace data {
class landmark;
} // namespace data

namespace match {

class scale_distance_filter {
public:
    enum class result {
        ok,
        too_near,
        too_far
    };

    scale_distance_filter() = default;
    scale_distance_filter(bool enabled, float margin_far, float margin_near);

    static scale_distance_filter from_yaml(const YAML::Node& yaml_node);

    result check(const data::landmark& lm, float cam_to_lm_dist) const;

    bool is_inside(const data::landmark& lm, float cam_to_lm_dist) const {
        return check(lm, cam_to_lm_dist) == result::ok;
    }

    bool is_enabled() const {
        return enabled_;
    }

    float margin_far() const {
        return margin_far_;
    }

    float margin_near() const {
        return margin_near_;
    }

private:
    bool enabled_ = true;
    float margin_far_ = 1.3f;
    float margin_near_ = 1.0f / 1.3f;
};

} // namespace match
} // namespace stella_vslam

#endif // STELLA_VSLAM_MATCH_SCALE_DISTANCE_FILTER_H
