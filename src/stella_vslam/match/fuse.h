#ifndef STELLA_VSLAM_MATCH_FUSE_H
#define STELLA_VSLAM_MATCH_FUSE_H

#include "stella_vslam/type.h"
#include "stella_vslam/match/base.h"
#include "stella_vslam/match/scale_distance_filter.h"

#include <memory>

namespace stella_vslam {

namespace data {
class keyframe;
class landmark;
class map_database;
} // namespace data

namespace match {

class fuse final {
public:
    explicit fuse(float lowe_ratio,
                  const scale_distance_filter& scale_dist_filter = scale_distance_filter(),
                  const distance_thresholds& dist_thrs = distance_thresholds(),
                  const float min_viewing_cos = 0.5f)
        : lowe_ratio_(lowe_ratio),
          scale_dist_filter_(scale_dist_filter),
          dist_thrs_(dist_thrs),
          min_viewing_cos_(min_viewing_cos) {}

    virtual ~fuse() = default;

    //! 3次元点(landmarks_to_check)をkeyframeに再投影し，keyframeで観測している3次元点と重複しているものを探す
    template<typename T>
    unsigned int detect_duplication(const std::shared_ptr<data::keyframe>& keyfrm,
                                    const Mat33_t& rot_cw,
                                    const Vec3_t& trans_cw,
                                    const T& landmarks_to_check,
                                    const float margin,
                                    std::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>>& duplicated_lms_in_keyfrm,
                                    std::unordered_map<unsigned int, std::shared_ptr<data::landmark>>& new_connections,
                                    bool do_reprojection_matching = false) const;

protected:
    const float lowe_ratio_;
    const scale_distance_filter scale_dist_filter_;
    const distance_thresholds dist_thrs_;
    const float min_viewing_cos_;
};

} // namespace match
} // namespace stella_vslam

#endif // STELLA_VSLAM_MATCH_FUSE_H
