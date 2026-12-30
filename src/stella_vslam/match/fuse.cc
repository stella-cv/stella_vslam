#include "stella_vslam/match/fuse.h"
#include "stella_vslam/camera/base.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/util/diagnostic_counters.h"

#include <vector>

namespace stella_vslam {
namespace match {

template<typename T>
unsigned int fuse::detect_duplication(const std::shared_ptr<data::keyframe>& keyfrm,
                                      const Mat33_t& rot_cw,
                                      const Vec3_t& trans_cw,
                                      const T& landmarks_to_check,
                                      const float margin,
                                      std::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>>& duplicated_lms_in_keyfrm,
                                      std::unordered_map<unsigned int, std::shared_ptr<data::landmark>>& new_connections,
                                      bool do_reprojection_matching) const {
    const Vec3_t trans_wc = -rot_cw.transpose() * trans_cw;
    unsigned int num_fused = 0;
    std::unordered_set<unsigned int> already_matched_idx_in_keyfrm;
    auto& diag = util::diagnostic_counters::instance();

    duplicated_lms_in_keyfrm.clear();

    for (auto& lm : landmarks_to_check) {
        if (!lm) {
            continue;
        }
        if (lm->will_be_erased()) {
            continue;
        }
        if (lm->is_observed_in_keyframe(keyfrm)) {
            continue;
        }

        // 3D point coordinates with the global reference
        const Vec3_t pos_w = lm->get_pos_in_world();

        // Reproject and compute visibility
        Vec2_t reproj;
        float x_right;
        const bool in_image = keyfrm->camera_->reproject_to_image(rot_cw, trans_cw, pos_w, reproj, x_right);

        // Ignore if it is reprojected outside the image
        if (!in_image) {
            diag.fuse_rej_out_of_image.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        // Check if it's within ORB scale levels
        const Vec3_t cam_to_lm_vec = pos_w - trans_wc;
        const auto cam_to_lm_dist = cam_to_lm_vec.norm();
        const auto dist_check = scale_dist_filter_.check(*lm, cam_to_lm_dist);
        if (dist_check != scale_distance_filter::result::ok) {
            if (dist_check == scale_distance_filter::result::too_near) {
                diag.fuse_rej_dist_near.fetch_add(1, std::memory_order_relaxed);
            }
            else {
                diag.fuse_rej_dist_far.fetch_add(1, std::memory_order_relaxed);
            }
            continue;
        }

        // Compute the angle formed by the average vector of the 3D point observation,
        // and discard it if it is wider than the threshold value (60 degrees)
        const Vec3_t obs_mean_normal = lm->get_obs_mean_normal();

        if (cam_to_lm_vec.dot(obs_mean_normal) < min_viewing_cos_ * cam_to_lm_dist) {
            diag.fuse_rej_viewing_angle.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        // Acquire keypoints in the cell where the reprojected 3D points exist
        const auto pred_scale_level = lm->predict_scale_level(cam_to_lm_dist, keyfrm->orb_params_->num_levels_, keyfrm->orb_params_->log_scale_factor_);
        const int min_level = std::max(0, static_cast<int>(pred_scale_level) - 1);
        const int max_level = std::min(keyfrm->orb_params_->num_levels_ - 1, pred_scale_level + 1);
        const auto indices = keyfrm->get_keypoints_in_cell(reproj(0), reproj(1), margin * keyfrm->orb_params_->scale_factors_.at(pred_scale_level), min_level, max_level);

        if (indices.empty()) {
            diag.fuse_rej_empty_cell.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        // Find a keypoint with the closest descriptor
        const auto lm_desc = lm->get_descriptor();

        unsigned int best_dist = MAX_HAMMING_DIST;
        int best_idx = -1;

        for (const auto idx : indices) {
            if (already_matched_idx_in_keyfrm.count(idx)) {
                continue;
            }
            const auto& undist_keypt = keyfrm->frm_obs_.undist_keypts_.at(idx);

            if (do_reprojection_matching) {
                const auto scale_level = static_cast<unsigned int>(undist_keypt.octave);
                if (!keyfrm->frm_obs_.stereo_x_right_.empty() && keyfrm->frm_obs_.stereo_x_right_.at(idx) >= 0) {
                    // Compute reprojection error with 3 degrees of freedom if a stereo match exists
                    const auto e_x = reproj(0) - undist_keypt.pt.x;
                    const auto e_y = reproj(1) - undist_keypt.pt.y;
                    const auto e_x_right = x_right - keyfrm->frm_obs_.stereo_x_right_.at(idx);
                    const auto reproj_error_sq = e_x * e_x + e_y * e_y + e_x_right * e_x_right;

                    // n=3
                    constexpr float chi_sq_3D = 7.81473;
                    if (chi_sq_3D < reproj_error_sq * keyfrm->orb_params_->inv_level_sigma_sq_.at(scale_level)) {
                        diag.fuse_rej_reproj_chi2.fetch_add(1, std::memory_order_relaxed);
                        continue;
                    }
                }
                else {
                    // Compute reprojection error with 2 degrees of freedom if a stereo match does not exist
                    const auto e_x = reproj(0) - undist_keypt.pt.x;
                    const auto e_y = reproj(1) - undist_keypt.pt.y;
                    const auto reproj_error_sq = e_x * e_x + e_y * e_y;

                    // n=2
                    constexpr float chi_sq_2D = 5.99146;
                    if (chi_sq_2D < reproj_error_sq * keyfrm->orb_params_->inv_level_sigma_sq_.at(scale_level)) {
                        diag.fuse_rej_reproj_chi2.fetch_add(1, std::memory_order_relaxed);
                        continue;
                    }
                }
            }

            const auto& desc = keyfrm->frm_obs_.descriptors_.row(idx);

            const auto hamm_dist = compute_descriptor_distance(lm_desc, desc);

            if (hamm_dist < best_dist) {
                best_dist = hamm_dist;
                best_idx = idx;
            }
        }

        if (dist_thrs_.low < best_dist) {
            diag.fuse_rej_desc_thr_low.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        already_matched_idx_in_keyfrm.insert(best_idx);
        auto lm_in_keyfrm = keyfrm->get_landmark(best_idx);
        if (lm_in_keyfrm) {
            // There is association between the 3D point and the keyframe
            // -> Duplication exists
            if (!lm_in_keyfrm->will_be_erased()) {
                duplicated_lms_in_keyfrm[lm] = lm_in_keyfrm;
            }
        }
        else {
            // There is no association between the 3D point and the keyframe
            // Add the observation information
            new_connections.emplace(best_idx, lm);
        }

        ++num_fused;
        diag.fuse_fused_or_connected.fetch_add(1, std::memory_order_relaxed);
    }

    return num_fused;
}

template unsigned int fuse::detect_duplication(const std::shared_ptr<data::keyframe>&,
                                               const Mat33_t&,
                                               const Vec3_t&,
                                               const std::vector<std::shared_ptr<data::landmark>>&,
                                               const float,
                                               std::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>>&,
                                               std::unordered_map<unsigned int, std::shared_ptr<data::landmark>>&,
                                               bool) const;
template unsigned int fuse::detect_duplication(const std::shared_ptr<data::keyframe>&,
                                               const Mat33_t&,
                                               const Vec3_t&,
                                               const id_ordered_set<std::shared_ptr<data::landmark>>&,
                                               const float,
                                               std::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>>&,
                                               std::unordered_map<unsigned int, std::shared_ptr<data::landmark>>&,
                                               bool) const;
template unsigned int fuse::detect_duplication(const std::shared_ptr<data::keyframe>&,
                                               const Mat33_t&,
                                               const Vec3_t&,
                                               const std::unordered_set<std::shared_ptr<data::landmark>>&,
                                               const float,
                                               std::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>>&,
                                               std::unordered_map<unsigned int, std::shared_ptr<data::landmark>>&,
                                               bool) const;
} // namespace match
} // namespace stella_vslam
