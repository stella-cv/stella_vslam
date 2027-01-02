#include "stella_vslam/camera/base.h"
#include "stella_vslam/data/bow_vocabulary.h"
#include "stella_vslam/data/frame.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/match/robust.h"
#include "stella_vslam/solve/essential_solver.h"
#include "stella_vslam/util/angle.h"
#include "stella_vslam/util/diagnostic_counters.h"

#include <cmath>
#include <cstdint>

namespace stella_vslam {
namespace match {

unsigned int robust::match_for_triangulation(const std::shared_ptr<data::keyframe>& keyfrm_1,
                                             const std::shared_ptr<data::keyframe>& keyfrm_2,
                                             const Mat33_t& E_12,
                                             std::vector<std::pair<unsigned int, unsigned int>>& matched_idx_pairs,
                                             const float residual_rad_thr) const {
    unsigned int num_matches = 0;
    uint64_t rej_desc_thr_low = 0;
    uint64_t rej_epipole = 0;
    uint64_t rej_epipolar_angle = 0;
    uint64_t rej_lowe_ratio = 0;
    auto& diag = util::diagnostic_counters::instance();

    // Project the center of keyframe 1 to keyframe 2
    // to acquire the epipole coordinates of the candidate keyframe
    const Vec3_t cam_center_1 = keyfrm_1->get_trans_wc();
    const Mat33_t rot_2w = keyfrm_2->get_rot_cw();
    const Vec3_t trans_2w = keyfrm_2->get_trans_cw();
    Vec3_t epiplane_in_keyfrm_2;
    const bool valid_epiplane = keyfrm_2->camera_->reproject_to_bearing(rot_2w, trans_2w, cam_center_1, epiplane_in_keyfrm_2);

    // Acquire the 3D point information of the keyframes
    const auto assoc_lms_in_keyfrm_1 = keyfrm_1->get_landmarks();
    const auto assoc_lms_in_keyfrm_2 = keyfrm_2->get_landmarks();
    const auto num_keypts_1 = keyfrm_1->frm_obs_.undist_keypts_.size();
    const auto num_keypts_2 = keyfrm_2->frm_obs_.undist_keypts_.size();
    const bool has_stereo_1 = !keyfrm_1->frm_obs_.stereo_x_right_.empty();
    const bool has_stereo_2 = !keyfrm_2->frm_obs_.stereo_x_right_.empty();

    // Precompute per-keypoint epipolar line norm and epipole proximity for keyframe 2
    // so the inner loop can reject ~98-99% of pairs with a single 3D dot product before descriptor distance.
    // The threshold of the minimum angle formed by the epipole and the bearing vector is 3.0 degree.
    constexpr double cos_dist_thr = 0.99862953475;
    std::vector<double> epi_norm_in_1(num_keypts_2, 0.0);
    std::vector<uint8_t> is_near_epipole_in_2(num_keypts_2, 0);
    for (unsigned int idx_2 = 0; idx_2 < num_keypts_2; ++idx_2) {
        if (assoc_lms_in_keyfrm_2.at(idx_2)) {
            continue;
        }
        const Vec3_t& bearing_2 = keyfrm_2->frm_obs_.bearings_.at(idx_2);
        epi_norm_in_1[idx_2] = (E_12 * bearing_2).norm();
        const bool is_stereo_keypt_2 = has_stereo_2 && 0 <= keyfrm_2->frm_obs_.stereo_x_right_.at(idx_2);
        if (valid_epiplane && !is_stereo_keypt_2 && cos_dist_thr < epiplane_in_keyfrm_2.dot(bearing_2)) {
            is_near_epipole_in_2[idx_2] = 1;
        }
    }
    const Mat33_t E_12_T = E_12.transpose();

    // Save the matching information
    // Discard the already matched keypoints in keyframe 2
    // to acquire a unique association to each keypoint in keyframe 1
    std::vector<bool> is_already_matched_in_keyfrm_2(num_keypts_2, false);
    // Save the keypoint idx in keyframe 2 which is already associated to the keypoint idx in keyframe 1
    std::vector<int> matched_indices_2_in_keyfrm_1(num_keypts_1, -1);

    for (unsigned int idx_1 = 0; idx_1 < num_keypts_1; ++idx_1) {
        const auto& lm_1 = assoc_lms_in_keyfrm_1.at(idx_1);
        // Ignore if the keypoint of keyframe is associated any 3D points
        if (lm_1) {
            continue;
        }

        // Check if it's a stereo keypoint or not
        const bool is_stereo_keypt_1 = has_stereo_1 && 0 <= keyfrm_1->frm_obs_.stereo_x_right_.at(idx_1);

        // Acquire the keypoints and ORB feature vectors
        const auto& keypt_1 = keyfrm_1->frm_obs_.undist_keypts_.at(idx_1);
        const Vec3_t& bearing_1 = keyfrm_1->frm_obs_.bearings_.at(idx_1);
        const auto& desc_1 = keyfrm_1->frm_obs_.descriptors_.row(idx_1);

        // Hoist epipolar plane normal and angular threshold out of the inner loop
        const Vec3_t epi_in_2 = E_12_T * bearing_1;
        const double thr_rad = static_cast<double>(residual_rad_thr) * keyfrm_1->orb_params_->scale_factors_.at(keypt_1.octave);
        const bool check_epi = (thr_rad <= M_PI / 2.0);
        const double sin_thr = check_epi ? std::sin(thr_rad) : 1.0;

        // Find a keypoint in keyframe 2 that has the minimum hamming distance
        unsigned int best_hamm_dist = MAX_HAMMING_DIST;
        int best_idx_2 = -1;
        unsigned int second_best_hamm_dist = MAX_HAMMING_DIST;

        for (unsigned int idx_2 = 0; idx_2 < num_keypts_2; ++idx_2) {
            // Ignore if the keypoint is associated any 3D points
            // (because this function is used for triangulation)
            const auto& lm_2 = assoc_lms_in_keyfrm_2.at(idx_2);
            if (lm_2) {
                continue;
            }

            // Ignore if matches are already aquired
            if (is_already_matched_in_keyfrm_2.at(idx_2)) {
                continue;
            }

            if (check_orientation_ && std::abs(util::angle::diff(keypt_1.angle, keyfrm_2->frm_obs_.undist_keypts_.at(idx_2).angle)) > 30.0) {
                continue;
            }

            // Do not use any keypoints near the epipole if both are not stereo keypoints
            if (!is_stereo_keypt_1 && is_near_epipole_in_2[idx_2]) {
                ++rej_epipole;
                continue;
            }

            // Check consistency in Matrix E before computing descriptor distance
            const Vec3_t& bearing_2 = keyfrm_2->frm_obs_.bearings_.at(idx_2);
            if (check_epi && std::abs(epi_in_2.dot(bearing_2)) >= sin_thr * epi_norm_in_1[idx_2]) {
                ++rej_epipolar_angle;
                continue;
            }

            // Compute the distance
            const auto& desc_2 = keyfrm_2->frm_obs_.descriptors_.row(idx_2);
            const auto hamm_dist = compute_descriptor_distance(desc_1, desc_2);

            if (dist_thrs_.low < hamm_dist) {
                ++rej_desc_thr_low;
                continue;
            }
            if (hamm_dist < best_hamm_dist) {
                second_best_hamm_dist = best_hamm_dist;
                best_hamm_dist = hamm_dist;
                best_idx_2 = idx_2;
            }
            else if (hamm_dist < second_best_hamm_dist) {
                second_best_hamm_dist = hamm_dist;
            }
        }

        if (best_idx_2 < 0) {
            continue;
        }

        // Ratio test
        if (lowe_ratio_ * second_best_hamm_dist < static_cast<float>(best_hamm_dist)) {
            ++rej_lowe_ratio;
            continue;
        }

        is_already_matched_in_keyfrm_2.at(best_idx_2) = true;
        matched_indices_2_in_keyfrm_1.at(idx_1) = best_idx_2;
        ++num_matches;
    }

    diag.robust_tri_rej_desc_thr_low.fetch_add(rej_desc_thr_low, std::memory_order_relaxed);
    diag.robust_tri_rej_epipole.fetch_add(rej_epipole, std::memory_order_relaxed);
    diag.robust_tri_rej_epipolar_angle.fetch_add(rej_epipolar_angle, std::memory_order_relaxed);
    diag.robust_tri_rej_lowe_ratio.fetch_add(rej_lowe_ratio, std::memory_order_relaxed);
    diag.robust_tri_matched.fetch_add(num_matches, std::memory_order_relaxed);

    matched_idx_pairs.clear();
    matched_idx_pairs.reserve(num_matches);

    for (unsigned int idx_1 = 0; idx_1 < matched_indices_2_in_keyfrm_1.size(); ++idx_1) {
        if (matched_indices_2_in_keyfrm_1.at(idx_1) < 0) {
            continue;
        }
        matched_idx_pairs.emplace_back(std::make_pair(idx_1, matched_indices_2_in_keyfrm_1.at(idx_1)));
    }

    return num_matches;
}

unsigned int robust::match_keyframes(const std::shared_ptr<data::keyframe>& keyfrm1, const std::shared_ptr<data::keyframe>& keyfrm2,
                                     std::vector<std::shared_ptr<data::landmark>>& matched_lms_in_frm,
                                     bool validate_with_essential_solver, bool use_fixed_seed) const {
    // Initialization
    const auto num_frm_keypts = keyfrm1->frm_obs_.undist_keypts_.size();
    const auto keyfrm_lms = keyfrm2->get_landmarks();
    unsigned int num_inlier_matches = 0;
    matched_lms_in_frm = std::vector<std::shared_ptr<data::landmark>>(num_frm_keypts, nullptr);

    // Compute brute-force match
    std::vector<std::pair<int, int>> matches;
    brute_force_match(keyfrm1->frm_obs_, keyfrm2, matches);

    // Extract only inliers with eight-point RANSAC
    if (validate_with_essential_solver) {
        solve::essential_solver solver(keyfrm1->frm_obs_.bearings_, keyfrm2->frm_obs_.bearings_, matches, use_fixed_seed);
        solver.find_via_ransac(50, false);
        if (!solver.solution_is_valid()) {
            return 0;
        }
        const auto is_inlier_matches = solver.get_inlier_matches();

        // Save the information
        for (unsigned int i = 0; i < matches.size(); ++i) {
            if (!is_inlier_matches.at(i)) {
                continue;
            }
            const auto frm_idx = matches.at(i).first;
            const auto keyfrm_idx = matches.at(i).second;

            matched_lms_in_frm.at(frm_idx) = keyfrm_lms.at(keyfrm_idx);
            ++num_inlier_matches;
        }
    }
    else {
        // Save the information
        for (unsigned int i = 0; i < matches.size(); ++i) {
            const auto frm_idx = matches.at(i).first;
            const auto keyfrm_idx = matches.at(i).second;

            matched_lms_in_frm.at(frm_idx) = keyfrm_lms.at(keyfrm_idx);
            ++num_inlier_matches;
        }
    }

    return num_inlier_matches;
}

unsigned int robust::match_frame_and_keyframe(data::frame& frm, const std::shared_ptr<data::keyframe>& keyfrm,
                                              std::vector<std::shared_ptr<data::landmark>>& matched_lms_in_frm,
                                              bool use_fixed_seed) const {
    // Initialization
    const auto num_frm_keypts = frm.frm_obs_.undist_keypts_.size();
    const auto keyfrm_lms = keyfrm->get_landmarks();
    unsigned int num_inlier_matches = 0;
    matched_lms_in_frm = std::vector<std::shared_ptr<data::landmark>>(num_frm_keypts, nullptr);

    // Compute brute-force match
    std::vector<std::pair<int, int>> matches;
    brute_force_match(frm.frm_obs_, keyfrm, matches);

    // Extract only inliers with RANSAC
    solve::essential_solver solver(frm.frm_obs_.bearings_, keyfrm->frm_obs_.bearings_, matches, use_fixed_seed);
    solver.find_via_ransac(1000, true);
    if (!solver.solution_is_valid()) {
        return 0;
    }
    const auto is_inlier_matches = solver.get_inlier_matches();

    // Save the information
    for (unsigned int i = 0; i < matches.size(); ++i) {
        if (!is_inlier_matches.at(i)) {
            continue;
        }
        const auto frm_idx = matches.at(i).first;
        const auto keyfrm_idx = matches.at(i).second;

        matched_lms_in_frm.at(frm_idx) = keyfrm_lms.at(keyfrm_idx);
        ++num_inlier_matches;
    }

    return num_inlier_matches;
}

unsigned int robust::brute_force_match(const data::frame_observation& frm_obs,
                                       const std::shared_ptr<data::keyframe>& keyfrm,
                                       std::vector<std::pair<int, int>>& matches) const {
    unsigned int num_matches = 0;

    // 1. Acquire the frame and keyframe information

    const auto num_keypts_1 = frm_obs.undist_keypts_.size();
    const auto num_keypts_2 = keyfrm->frm_obs_.undist_keypts_.size();
    const auto keypts_1 = frm_obs.undist_keypts_;
    const auto keypts_2 = keyfrm->frm_obs_.undist_keypts_;
    const auto lms_2 = keyfrm->get_landmarks();
    const auto& descs_1 = frm_obs.descriptors_;
    const auto& descs_2 = keyfrm->frm_obs_.descriptors_;

    // 2. Acquire ORB descriptors in the keyframe which are the first and second closest to the descriptors in the frame
    //    it is assumed that keypoint in the keyframe are associated to 3D points

    // Index 2 associated to each index 1
    auto matched_indices_2_in_1 = std::vector<int>(num_keypts_1, -1);
    // Avoid duplication
    std::unordered_set<int> already_matched_indices_1;

    for (unsigned int idx_2 = 0; idx_2 < num_keypts_2; ++idx_2) {
        // 3次元点が有効なもののみ対象にする
        const auto& lm_2 = lms_2.at(idx_2);
        if (!lm_2) {
            continue;
        }
        if (lm_2->will_be_erased()) {
            continue;
        }

        // Acquire the descriptor for index 2
        const auto& desc_2 = descs_2.row(idx_2);

        // Acquire the descriptors in the frame which are the first and second closest to the descriptor in the keyframe
        unsigned int best_hamm_dist = MAX_HAMMING_DIST;
        int best_idx_1 = -1;
        unsigned int second_best_hamm_dist = MAX_HAMMING_DIST;

        for (unsigned int idx_1 = 0; idx_1 < num_keypts_1; ++idx_1) {
            // Avoid duplication
            if (static_cast<bool>(already_matched_indices_1.count(idx_1))) {
                continue;
            }

            if (check_orientation_ && std::abs(util::angle::diff(keypts_1.at(idx_1).angle, keypts_2.at(idx_2).angle)) > 30.0) {
                continue;
            }

            const auto& desc_1 = descs_1.row(idx_1);

            const auto hamm_dist = compute_descriptor_distance(desc_2, desc_1);

            if (hamm_dist < best_hamm_dist) {
                second_best_hamm_dist = best_hamm_dist;
                best_hamm_dist = hamm_dist;
                best_idx_1 = idx_1;
            }
            else if (hamm_dist < second_best_hamm_dist) {
                second_best_hamm_dist = hamm_dist;
            }
        }

        if (dist_thrs_.low < best_hamm_dist) {
            continue;
        }

        if (best_idx_1 < 0) {
            continue;
        }

        // Ratio test
        if (lowe_ratio_ * second_best_hamm_dist < static_cast<float>(best_hamm_dist)) {
            continue;
        }

        matched_indices_2_in_1.at(best_idx_1) = idx_2;
        // Avoid duplication
        already_matched_indices_1.insert(best_idx_1);

        ++num_matches;
    }

    matches.clear();
    matches.reserve(num_matches);
    for (unsigned int idx_1 = 0; idx_1 < matched_indices_2_in_1.size(); ++idx_1) {
        const auto idx_2 = matched_indices_2_in_1.at(idx_1);
        if (idx_2 < 0) {
            continue;
        }
        matches.emplace_back(std::make_pair(idx_1, idx_2));
    }

    return num_matches;
}

} // namespace match
} // namespace stella_vslam
