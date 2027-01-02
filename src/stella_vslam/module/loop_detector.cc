#include "stella_vslam/data/bow_database.h"
#include "stella_vslam/data/bow_vocabulary.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/match/bow_tree.h"
#include "stella_vslam/match/projection.h"
#include "stella_vslam/match/robust.h"
#include "stella_vslam/module/loop_detector.h"
#include "stella_vslam/optimize/pose_optimizer_factory.h"
#include "stella_vslam/solve/pnp_solver.h"
#include "stella_vslam/util/converter.h"
#include "stella_vslam/util/fancy_index.h"

#include <algorithm>
#include <cmath>
#include <queue>
#include <spdlog/spdlog.h>

namespace stella_vslam {
namespace module {

loop_detector::loop_detector(data::bow_database* bow_db, data::bow_vocabulary* bow_vocab, const YAML::Node& yaml_node, const bool fix_scale_in_Sim3_estimation,
                             const match::scale_distance_filter& scale_dist_filter,
                             const match::distance_thresholds& desc_dist_thrs)
    : bow_db_(bow_db), bow_vocab_(bow_vocab), transform_optimizer_(fix_scale_in_Sim3_estimation), pose_optimizer_(optimize::pose_optimizer_factory::create(yaml_node)),
      loop_detector_is_enabled_(yaml_node["enabled"].as<bool>(true)),
      fix_scale_in_Sim3_estimation_(fix_scale_in_Sim3_estimation),
      num_final_matches_thr_(yaml_node["num_final_matches_threshold"].as<unsigned int>(40)),
      min_continuity_(yaml_node["min_continuity"].as<unsigned int>(3)),
      reject_by_graph_distance_(yaml_node["reject_by_graph_distance"].as<bool>(false)),
      min_distance_on_graph_(yaml_node["min_distance_on_graph"].as<unsigned int>(50)),
      num_matches_thr_(yaml_node["num_matches_thr"].as<unsigned int>(20)),
      num_matches_thr_brute_force_(yaml_node["num_matches_thr_robust_matcher"].as<unsigned int>(0)),
      num_optimized_inliers_thr_(yaml_node["num_optimized_inliers_thr"].as<unsigned int>(20)),
      top_n_covisibilities_to_search_(yaml_node["top_n_covisibilities_to_search"].as<unsigned int>(0)),
      use_idf_query_(yaml_node["use_idf_query"].as<bool>(false)),
      max_word_df_ratio_(yaml_node["max_word_df_ratio"].as<float>(0.15f)),
      max_num_candidates_(yaml_node["max_num_candidates"].as<unsigned int>(5)),
      min_scale_ratio_(yaml_node["min_scale_ratio"].as<double>(0.0)),
      max_scale_ratio_(yaml_node["max_scale_ratio"].as<double>(0.0)),
      min_loop_interval_kfs_(yaml_node["min_loop_interval_kfs"].as<unsigned int>(10)),
      min_consistent_sim3_kfs_(yaml_node["min_consistent_sim3_kfs"].as<unsigned int>(1)),
      sim3_consistency_window_kfs_(yaml_node["sim3_consistency_window_kfs"].as<unsigned int>(12)),
      sim3_consistency_max_pos_diff_(yaml_node["sim3_consistency_max_pos_diff"].as<double>(1.5)),
      sim3_consistency_max_rot_deg_(yaml_node["sim3_consistency_max_rot_deg"].as<double>(8.0)),
      sim3_consistency_max_scale_diff_(yaml_node["sim3_consistency_max_scale_diff"].as<double>(0.15)),
      use_fixed_seed_(yaml_node["use_fixed_seed"].as<bool>(false)),
      num_common_words_thr_ratio_(yaml_node["num_common_words_thr_ratio"].as<float>(0.8f)),
      scale_dist_filter_(scale_dist_filter),
      desc_dist_thrs_(desc_dist_thrs) {
    if (min_scale_ratio_ > 0.0 && max_scale_ratio_ > 0.0 && min_scale_ratio_ > max_scale_ratio_) {
        spdlog::warn("LoopDetector: min_scale_ratio ({}) > max_scale_ratio ({}); all loop candidates will be rejected",
                     min_scale_ratio_, max_scale_ratio_);
    }
    spdlog::debug("CONSTRUCT: loop_detector");
}

void loop_detector::enable_loop_detector() {
    loop_detector_is_enabled_ = true;
}

void loop_detector::disable_loop_detector() {
    loop_detector_is_enabled_ = false;
}

bool loop_detector::is_enabled() const {
    return loop_detector_is_enabled_;
}

void loop_detector::set_current_keyframe(const std::shared_ptr<data::keyframe>& keyfrm) {
    cur_keyfrm_ = keyfrm;
    loop_candidates_to_validate_.clear();
}

void loop_detector::insert_unique_candidate(const std::shared_ptr<data::keyframe>& keyfrm) {
    if (!keyfrm) {
        return;
    }
    for (const auto& existing : loop_candidates_to_validate_) {
        if (existing && existing->id_ == keyfrm->id_) {
            return;
        }
    }
    loop_candidates_to_validate_.push_back(keyfrm);
}

bool loop_detector::detect_loop_candidates() {
    skip_temporal_consistency_ = false;
    ++cur_keyfrm_seq_idx_;
    auto succeeded = detect_loop_candidates_impl();
    // register to the BoW database
    bow_db_->add_keyframe(cur_keyfrm_);
    return succeeded;
}

void loop_detector::add_loop_candidate(const std::shared_ptr<data::keyframe>& keyfrm) {
    skip_temporal_consistency_ = true;
    if (top_n_covisibilities_to_search_ > 0) {
        insert_unique_candidate(keyfrm);
        auto covisibilities = keyfrm->graph_node_->get_top_n_covisibilities(top_n_covisibilities_to_search_);
        for (const auto& covisibility : covisibilities) {
            insert_unique_candidate(covisibility);
        }
    }
    else {
        insert_unique_candidate(keyfrm);
    }
}

bool loop_detector::detect_loop_candidates_impl() {
    // if the loop detector is disabled or the loop has been corrected recently,
    // cannot perform the loop correction
    const unsigned int min_interval = has_prev_loop_correction_ ? min_loop_interval_kfs_ : 10;
    if (!loop_detector_is_enabled_
        || cur_keyfrm_->id_ < prev_loop_correct_keyfrm_id_
        || (cur_keyfrm_->id_ - prev_loop_correct_keyfrm_id_) < min_interval) {
        return false;
    }

    // 1. search loop candidates by inquiring to the BoW database

    // Not searching near frames of query_keyframe
    std::set<std::shared_ptr<data::keyframe>> keyfrms_to_reject;
    if (!reject_by_graph_distance_) {
        keyfrms_to_reject = cur_keyfrm_->graph_node_->get_connected_keyframes();
        keyfrms_to_reject.insert(cur_keyfrm_);
    }
    else {
        std::queue<std::pair<std::shared_ptr<data::keyframe>, int>> targets;
        targets.emplace(cur_keyfrm_, 0);
        keyfrms_to_reject.insert(cur_keyfrm_);
        while (!targets.empty()) {
            auto keyfrm_distance_pair = targets.front();
            targets.pop();
            auto& keyfrm = keyfrm_distance_pair.first;
            auto& distance = keyfrm_distance_pair.second;
            if (distance + 1 < min_distance_on_graph_) {
                // search parent
                const auto parent = keyfrm->graph_node_->get_spanning_parent();
                if (parent && !static_cast<bool>(keyfrms_to_reject.count(parent))) {
                    keyfrms_to_reject.insert(parent);
                    targets.emplace(parent, distance + 1);
                }
                // search loop_edges
                for (const auto& node : keyfrm->graph_node_->get_loop_edges()) {
                    if (!node || static_cast<bool>(keyfrms_to_reject.count(node))) {
                        continue;
                    }
                    keyfrms_to_reject.insert(node);
                    targets.emplace(node, distance + 1);
                }
                // search children
                for (const auto& child : keyfrm->graph_node_->get_spanning_children()) {
                    if (!child || static_cast<bool>(keyfrms_to_reject.count(child))) {
                        continue;
                    }
                    keyfrms_to_reject.insert(child);
                    targets.emplace(child, distance + 1);
                }
            }
        }
    }

    std::vector<std::shared_ptr<data::keyframe>> init_loop_candidates;
    if (use_idf_query_) {
        init_loop_candidates = bow_db_->acquire_keyframes_tfidf(
            cur_keyfrm_->bow_vec_, max_num_candidates_, max_word_df_ratio_, keyfrms_to_reject);
    }
    else {
        // 1-1. before inquiring, compute the minimum score of BoW similarity between the current and each of the covisibilities
        const float min_score = compute_min_score_in_covisibilities(cur_keyfrm_);
        // 1-2. inquiring to the BoW database about the similar keyframe whose score is not lower than min_score
        init_loop_candidates = bow_db_->acquire_keyframes(
            cur_keyfrm_->bow_vec_, min_score, num_common_words_thr_ratio_, keyfrms_to_reject);
    }

    // 1-3. if no candidates are found, cannot perform the loop correction

    if (init_loop_candidates.empty()) {
        // clear the buffer because any candidates are not found
        cont_detected_keyfrm_sets_.clear();
        return false;
    }

    loop_candidates_to_validate_.clear();
    if (use_idf_query_ && (min_consistent_sim3_kfs_ > 1 || min_continuity_ == 0)) {
        // When using top-K TF-IDF retrieval with multi-KF Sim3 consistency (or min_continuity == 0),
        // validate top-K candidates directly in descending TF-IDF score order.
        for (const auto& cand : init_loop_candidates) {
            insert_unique_candidate(cand);
        }
    }
    else {
        // 2. From now on, we treat each of the candidates as "keyframe set" in order to improve robustness of loop detection
        //    the number of each of the candidate keyframe sets that detected are counted every time when this member functions is called
        //    if the keyframe sets were detected at the previous call, it is contained in `cont_detected_keyfrm_sets_`
        //    (note that "match of two keyframe sets" means the intersection of the two sets is NOT empty)
        const auto curr_cont_detected_keyfrm_sets = find_continuously_detected_keyframe_sets(cont_detected_keyfrm_sets_, init_loop_candidates);

        // 3. if the number of the detection is equal or greater than the threshold (`min_continuity_`),
        //    adopt it as one of the loop candidates
        for (auto& curr : curr_cont_detected_keyfrm_sets) {
            const auto candidate_keyfrm = curr.lead_keyfrm_;
            const auto continuity = curr.continuity_;
            // check if the number of the detection is equal or greater than the threshold
            if (min_continuity_ <= continuity) {
                // adopt as the candidates
                insert_unique_candidate(candidate_keyfrm);
            }
        }

        // 4. Update the members for the next call of this function
        cont_detected_keyfrm_sets_ = curr_cont_detected_keyfrm_sets;
    }

    // 5. Add top n covisibilities to the candidates

    if (top_n_covisibilities_to_search_ > 0) {
        auto candidates = loop_candidates_to_validate_;
        for (auto& keyfrm : candidates) {
            auto covisibilities = keyfrm->graph_node_->get_top_n_covisibilities(top_n_covisibilities_to_search_);
            for (const auto& covisibility : covisibilities) {
                if (!static_cast<bool>(keyfrms_to_reject.count(covisibility))) {
                    insert_unique_candidate(covisibility);
                }
            }
        }
    }

    // return any candidate is found or not
    return !loop_candidates_to_validate_.empty();
}

bool loop_detector::validate_candidates() {
    // disallow the removal of the candidates
    for (const auto& candidate : loop_candidates_to_validate_) {
        candidate->set_not_to_be_erased();
    }

    auto succeeded = validate_candidates_impl();
    if (succeeded) {
        // allow the removal of the candidates except for the selected one
        for (const auto& loop_candidate : loop_candidates_to_validate_) {
            if (*loop_candidate == *selected_candidate_) {
                continue;
            }
            loop_candidate->set_to_be_erased();
        }
    }
    else {
        // allow the removal of all of the candidates
        for (const auto& loop_candidate : loop_candidates_to_validate_) {
            loop_candidate->set_to_be_erased();
        }
    }
    return succeeded;
}

bool loop_detector::validate_candidates_impl() {
    // 1. for each of the candidates, estimate and validate the Sim3 between it and the current keyframe using the observed landmarks
    //    then, select ONE candaite

    const bool candidate_is_found = select_loop_candidate_via_Sim3(loop_candidates_to_validate_, selected_candidate_,
                                                                   g2o_Sim3_world_to_curr_, curr_match_lms_observed_in_cand_);
    Sim3_world_to_curr_ = util::converter::to_eigen_mat(g2o_Sim3_world_to_curr_);

    if (!candidate_is_found) {
        return false;
    }

    spdlog::debug("detect loop candidate via Sim3 estimation: keyframe {} - keyframe {}", selected_candidate_->id_, cur_keyfrm_->id_);

    // 2. reproject the landmarks observed in covisibilities of the selected candidate to the current keyframe,
    //    then acquire the extra 2D-3D matches

    // matches between the keypoints in the current and the landmarks observed in the covisibilities of the selected candidate
    curr_match_lms_observed_in_cand_covis_.clear();

    auto cand_covisibilities = selected_candidate_->graph_node_->get_covisibilities();
    cand_covisibilities.push_back(selected_candidate_);

    // acquire all of the landmarks observed in the covisibilities of the candidate
    // check the already inserted landmarks
    std::unordered_set<std::shared_ptr<data::landmark>> already_inserted;
    for (const auto& covisibility : cand_covisibilities) {
        const auto lms_in_covisibility = covisibility->get_landmarks();
        for (const auto& lm : lms_in_covisibility) {
            if (!lm) {
                continue;
            }
            if (lm->will_be_erased()) {
                continue;
            }

            if (already_inserted.count(lm)) {
                continue;
            }
            curr_match_lms_observed_in_cand_covis_.push_back(lm);
            already_inserted.insert(lm);
        }
    }

    // reproject the landmarks observed in the covisibilities of the candidate to the current keyframe using Sim3 `Sim3_world_to_curr_`,
    // then, acquire the extra 2D-3D matches
    // however, landmarks in `curr_match_lms_observed_in_cand_` are already matched with keypoints in the current keyframe,
    // thus they are excluded from the reprojection
    match::projection projection_matcher(0.75, true, scale_dist_filter_, desc_dist_thrs_);
    projection_matcher.match_by_Sim3_transform(cur_keyfrm_, Sim3_world_to_curr_, curr_match_lms_observed_in_cand_covis_,
                                               curr_match_lms_observed_in_cand_, 10);

    // count up the matches
    unsigned int num_final_matches = 0;
    for (const auto& curr_assoc_lm_in_cand : curr_match_lms_observed_in_cand_) {
        if (curr_assoc_lm_in_cand) {
            ++num_final_matches;
        }
    }

    spdlog::debug("acquired {} matches after projection-match", num_final_matches);

    if (num_final_matches < num_final_matches_thr_) {
        spdlog::debug("destruct loop candidate because enough matches not acquired (< {})", num_final_matches_thr_);
        return false;
    }

    // 3. Multi-KF temporal Sim3 consistency verification (for automatic loop detection)
    if (!skip_temporal_consistency_ && min_consistent_sim3_kfs_ > 1) {
        const g2o::Sim3 T_curr_w_open(cur_keyfrm_->get_rot_cw(), cur_keyfrm_->get_trans_cw(), 1.0);
        const g2o::Sim3 delta_sim3 = g2o_Sim3_world_to_curr_.inverse() * T_curr_w_open;
        const Vec3_t t_wc_open = cur_keyfrm_->get_trans_wc();

        while (!recent_sim3_detections_.empty()
               && (cur_keyfrm_seq_idx_ - recent_sim3_detections_.front().seq_idx_) > sim3_consistency_window_kfs_) {
            recent_sim3_detections_.pop_front();
        }

        unsigned int consistent_cnt = 1;
        for (const auto& prev : recent_sim3_detections_) {
            const Vec3_t p1 = delta_sim3.map(t_wc_open);
            const Vec3_t p2 = prev.delta_sim3_.map(t_wc_open);
            const double pos_diff = (p1 - p2).norm();

            const Mat33_t dR = delta_sim3.rotation().toRotationMatrix().transpose()
                               * prev.delta_sim3_.rotation().toRotationMatrix();
            const double cos_angle = std::max(-1.0, std::min(1.0, (dR.trace() - 1.0) * 0.5));
            const double rot_diff_deg = std::acos(cos_angle) * 180.0 / M_PI;

            const double scale_diff = std::abs(std::log(delta_sim3.scale() / prev.delta_sim3_.scale()));

            if (pos_diff <= sim3_consistency_max_pos_diff_
                && rot_diff_deg <= sim3_consistency_max_rot_deg_
                && scale_diff <= sim3_consistency_max_scale_diff_) {
                ++consistent_cnt;
            }
        }

        sim3_detection_record rec;
        rec.seq_idx_ = cur_keyfrm_seq_idx_;
        rec.delta_sim3_ = delta_sim3;
        recent_sim3_detections_.push_back(rec);

        if (consistent_cnt < min_consistent_sim3_kfs_) {
            spdlog::debug("loop candidate {} - {} waiting for temporal Sim3 consistency ({}/{}, scale={:.3f}, matches={})",
                          selected_candidate_->id_, cur_keyfrm_->id_, consistent_cnt, min_consistent_sim3_kfs_,
                          g2o_Sim3_world_to_curr_.scale(), num_final_matches);
            return false;
        }
        spdlog::info("confirmed loop candidate {} - {} via multi-KF Sim3 consistency ({}/{}, scale={:.3f}, matches={})",
                     selected_candidate_->id_, cur_keyfrm_->id_, consistent_cnt, min_consistent_sim3_kfs_,
                     g2o_Sim3_world_to_curr_.scale(), num_final_matches);
    }

    return true;
}

float loop_detector::compute_min_score_in_covisibilities(const std::shared_ptr<data::keyframe>& keyfrm) const {
    // the maximum of score is 1.0
    float min_score = 1.0;

    // search the mininum score among covisibilities
    const auto covisibilities = keyfrm->graph_node_->get_covisibilities();
    const auto& bow_vec_1 = keyfrm->bow_vec_;
    for (const auto& covisibility : covisibilities) {
        if (covisibility->will_be_erased()) {
            continue;
        }
        const auto& bow_vec_2 = covisibility->bow_vec_;

        const auto score = data::bow_vocabulary_util::score(bow_vocab_, bow_vec_1, bow_vec_2);
        if (score < min_score) {
            min_score = score;
        }
    }

    return min_score;
}

keyframe_sets loop_detector::find_continuously_detected_keyframe_sets(const keyframe_sets& prev_cont_detected_keyfrm_sets,
                                                                      const std::vector<std::shared_ptr<data::keyframe>>& keyfrms_to_search) const {
    // count up the number of the detection of each of the keyframe sets

    // buffer to store continuity and keyframe set
    keyframe_sets curr_cont_detected_keyfrm_sets;

    // check the already counted keyframe sets to prevent from counting the same set twice
    std::map<std::set<std::shared_ptr<data::keyframe>>, bool> already_checked;
    for (const auto& prev : prev_cont_detected_keyfrm_sets) {
        already_checked[prev.keyfrm_set_] = false;
    }

    for (const auto& keyfrm_to_search : keyfrms_to_search) {
        // enlarge the candidate to the "keyframe set"
        const auto keyfrm_set = keyfrm_to_search->graph_node_->get_connected_keyframes();

        // check if the initialization of the buffer is needed or not
        bool initialization_is_needed = true;

        // check continuity for each of the previously detected keyframe set
        for (const auto& prev : prev_cont_detected_keyfrm_sets) {
            // prev.keyfrm_set_: keyframe set
            // prev.lead_keyfrm_: the leader keyframe of the set
            // prev.continuity_: continuity

            // check if the keyframe set is already counted or not
            if (already_checked.at(prev.keyfrm_set_)) {
                continue;
            }

            // compute intersection between the previous set and the current set, then check if it is empty or not
            if (prev.intersection_is_empty(keyfrm_set)) {
                continue;
            }

            // initialization is not needed because any candidate is found
            initialization_is_needed = false;

            // create the new statistics by incrementing the continuity
            const auto curr_continuity = prev.continuity_ + 1;
            curr_cont_detected_keyfrm_sets.emplace_back(
                keyframe_set{keyfrm_set, keyfrm_to_search, curr_continuity});

            // this keyframe set is already checked
            already_checked.at(prev.keyfrm_set_) = true;
        }

        // if initialization is needed, add the new statistics
        if (initialization_is_needed) {
            curr_cont_detected_keyfrm_sets.emplace_back(
                keyframe_set{keyfrm_set, keyfrm_to_search, 0});
        }
    }

    return curr_cont_detected_keyfrm_sets;
}

bool loop_detector::select_loop_candidate_via_Sim3(const std::vector<std::shared_ptr<data::keyframe>>& loop_candidates,
                                                   std::shared_ptr<data::keyframe>& selected_candidate,
                                                   g2o::Sim3& g2o_Sim3_world_to_curr,
                                                   std::vector<std::shared_ptr<data::landmark>>& curr_match_lms_observed_in_cand) const {
    // estimate and the Sim3 between the current keyframe and each of the candidates using the observed landmarks
    // the Sim3 is estimated both in linear and non-linear ways
    // if the inlier after the estimation is lower than the threshold, discard tha candidate

    match::robust robust_matcher(0.75, false, desc_dist_thrs_);
    match::bow_tree bow_matcher(0.75, false, desc_dist_thrs_);
    match::projection projection_matcher(0.75, false, scale_dist_filter_, desc_dist_thrs_);

    for (const auto& candidate : loop_candidates) {
        if (candidate->will_be_erased()) {
            continue;
        }

        // estimate the matches between the keypoints in the current keyframe and the landmarks observed in the candidate
        curr_match_lms_observed_in_cand.clear();
        const auto num_matches = bow_matcher.match_keyframes(cur_keyfrm_, candidate, curr_match_lms_observed_in_cand);

        // check the threshold
        if (num_matches < num_matches_thr_) {
            continue;
        }

        spdlog::debug("Checking if the loop candidate is appropriate: keyframe {} - keyframe {} (num_matches: {})", candidate->id_, cur_keyfrm_->id_, num_matches);

        if (num_matches_thr_brute_force_ > 0) {
            // Look for more correspondence over more time
            const auto num_matches_brute_force = robust_matcher.match_keyframes(cur_keyfrm_, candidate, curr_match_lms_observed_in_cand, false);

            spdlog::debug("num_matches_brute_force: {}", num_matches_brute_force);

            if (num_matches_brute_force < num_matches_thr_brute_force_) {
                continue;
            }
        }

        std::vector<unsigned int> valid_indices;
        valid_indices.reserve(curr_match_lms_observed_in_cand.size());
        for (unsigned int idx = 0; idx < curr_match_lms_observed_in_cand.size(); ++idx) {
            auto lm = curr_match_lms_observed_in_cand.at(idx);
            if (!lm) {
                continue;
            }
            if (lm->will_be_erased()) {
                continue;
            }
            valid_indices.push_back(idx);
        }

        // Resample valid elements
        const auto valid_bearings = util::resample_by_indices(cur_keyfrm_->frm_obs_.bearings_, valid_indices);
        const auto valid_keypts = util::resample_by_indices(cur_keyfrm_->frm_obs_.undist_keypts_, valid_indices);
        std::vector<int> octaves(valid_indices.size());
        for (unsigned int i = 0; i < valid_indices.size(); ++i) {
            octaves.at(i) = valid_keypts.at(i).octave;
        }
        const auto valid_assoc_lms = util::resample_by_indices(curr_match_lms_observed_in_cand, valid_indices);
        eigen_alloc_vector<Vec3_t> valid_points(valid_indices.size());
        for (unsigned int i = 0; i < valid_indices.size(); ++i) {
            valid_points.at(i) = valid_assoc_lms.at(i)->get_pos_in_world();
        }
        // Setup PnP solver
        auto pnp_solver = std::unique_ptr<solve::pnp_solver>(new solve::pnp_solver(valid_bearings, octaves, valid_points,
                                                                                   cur_keyfrm_->orb_params_->scale_factors_,
                                                                                   10, use_fixed_seed_));

        pnp_solver->find_via_ransac(30, false);
        if (!pnp_solver->solution_is_valid()) {
            spdlog::debug("solution is not valid.");
            continue;
        }

        const auto inlier_indices = util::resample_by_indices(valid_indices, pnp_solver->get_inlier_flags());

        // Set 2D-3D matches for the pose optimization
        auto lms_in_cand = std::vector<std::shared_ptr<data::landmark>>(cur_keyfrm_->frm_obs_.undist_keypts_.size(), nullptr);
        for (const auto idx : inlier_indices) {
            // Set only the valid 3D points to the current frame
            lms_in_cand.at(idx) = curr_match_lms_observed_in_cand.at(idx);
        }
        curr_match_lms_observed_in_cand = lms_in_cand;

        // Pose optimization
        std::vector<bool> outlier_flags;
        Mat44_t optimized_pose;
        auto num_valid_obs = pose_optimizer_->optimize(pnp_solver->get_best_cam_pose(), cur_keyfrm_->frm_obs_, cur_keyfrm_->orb_params_, cur_keyfrm_->camera_,
                                                       curr_match_lms_observed_in_cand, optimized_pose, outlier_flags);

        // Discard the candidate if the number of the inliers is less than the threshold
        const int min_num_matches_after_pose_optimize = 10;
        if (num_valid_obs < min_num_matches_after_pose_optimize) {
            spdlog::debug("1. Number of inliers ({}) < threshold ({})", num_valid_obs, min_num_matches_after_pose_optimize);
            continue;
        }

        // Reject outliers
        for (unsigned int idx = 0; idx < cur_keyfrm_->frm_obs_.undist_keypts_.size(); idx++) {
            if (!outlier_flags.at(idx)) {
                continue;
            }
            lms_in_cand.at(idx) = nullptr;
        }

        std::set<std::shared_ptr<data::landmark>> already_found_landmarks;
        for (const auto idx : inlier_indices) {
            if (outlier_flags.at(idx)) {
                continue;
            }
            // Record the 3D points already associated to the frame keypoints
            already_found_landmarks.insert(curr_match_lms_observed_in_cand.at(idx));
        }

        // Projection match based on the pre-optimized camera pose
        auto num_found = projection_matcher.match_frame_and_keyframe(optimized_pose, cur_keyfrm_->camera_, cur_keyfrm_->frm_obs_,
                                                                     cur_keyfrm_->orb_params_, curr_match_lms_observed_in_cand,
                                                                     candidate, already_found_landmarks, 10, desc_dist_thrs_.high);
        // Discard the candidate if the number of the inliers is less than the threshold
        const unsigned int min_num_valid_obs1 = 25;
        if (already_found_landmarks.size() + num_found < min_num_valid_obs1) {
            spdlog::debug("2. Number of matches ({}) < threshold ({})",
                          already_found_landmarks.size() + num_found, min_num_valid_obs1);
            continue;
        }

        Mat44_t optimized_pose1;
        std::vector<bool> outlier_flags1;
        auto num_valid_obs1 = pose_optimizer_->optimize(optimized_pose,
                                                        cur_keyfrm_->frm_obs_, cur_keyfrm_->orb_params_, cur_keyfrm_->camera_,
                                                        curr_match_lms_observed_in_cand, optimized_pose1, outlier_flags1);

        if (num_valid_obs1 < min_num_valid_obs1) {
            spdlog::debug("2. Number of inliers ({}) < threshold ({})", num_valid_obs1, min_num_valid_obs1);
            continue;
        }

        // Exclude the already-associated landmarks
        std::set<std::shared_ptr<data::landmark>> already_found_landmarks1;
        for (unsigned int idx = 0; idx < cur_keyfrm_->frm_obs_.undist_keypts_.size(); ++idx) {
            if (!curr_match_lms_observed_in_cand.at(idx)) {
                continue;
            }
            already_found_landmarks1.insert(curr_match_lms_observed_in_cand.at(idx));
        }
        // Apply projection match again, then set the 2D-3D matches
        auto num_additional = projection_matcher.match_frame_and_keyframe(optimized_pose1, cur_keyfrm_->camera_, cur_keyfrm_->frm_obs_,
                                                                          cur_keyfrm_->orb_params_, curr_match_lms_observed_in_cand,
                                                                          candidate, already_found_landmarks1, 3, desc_dist_thrs_.mid());

        const unsigned int min_num_valid_obs2 = 40;
        // Discard if the number of the observations is less than the threshold
        if (num_valid_obs1 + num_additional < min_num_valid_obs2) {
            spdlog::debug("3. Number of matches ({}) < threshold ({})", num_valid_obs1 + num_additional, min_num_valid_obs2);
            continue;
        }

        // Perform optimization again
        Mat44_t optimized_pose2;
        std::vector<bool> outlier_flags2;
        auto num_valid_obs2 = pose_optimizer_->optimize(optimized_pose1,
                                                        cur_keyfrm_->frm_obs_, cur_keyfrm_->orb_params_, cur_keyfrm_->camera_,
                                                        curr_match_lms_observed_in_cand, optimized_pose2, outlier_flags2);

        // Discard if falling below the threshold
        if (num_valid_obs2 < min_num_valid_obs2) {
            spdlog::debug("3. Number of inliers ({}) < threshold ({})", num_valid_obs2, min_num_valid_obs2);
            continue;
        }

        // Reject outliers
        for (unsigned int idx = 0; idx < cur_keyfrm_->frm_obs_.undist_keypts_.size(); ++idx) {
            if (!outlier_flags2.at(idx)) {
                continue;
            }
            curr_match_lms_observed_in_cand.at(idx) = nullptr;
        }

        const Mat44_t pose_1w_in_cand = optimized_pose2;
        const Mat33_t rot_1w_in_cand = pose_1w_in_cand.block<3, 3>(0, 0);
        const Vec3_t trans_1w_in_cand = pose_1w_in_cand.block<3, 1>(0, 3);
        auto lms_curr = cur_keyfrm_->get_landmarks();
        std::vector<float> scales;
        for (unsigned int idx = 0; idx < lms_curr.size(); ++idx) {
            auto& lm_curr = lms_curr.at(idx);
            auto& lm_cand = curr_match_lms_observed_in_cand.at(idx);
            if (!lm_cand || !lm_curr) {
                continue;
            }
            if (lm_cand->will_be_erased() || lm_curr->will_be_erased()) {
                continue;
            }
            const Vec3_t pos_w_lm_cand = lm_cand->get_pos_in_world();
            const Vec3_t pos_w_lm_curr = lm_curr->get_pos_in_world();
            const Vec3_t pos_1_in_cand = rot_1w_in_cand * pos_w_lm_cand + trans_1w_in_cand;
            const Vec3_t pos_1_in_curr = cur_keyfrm_->get_rot_cw() * pos_w_lm_curr + cur_keyfrm_->get_trans_cw();
            const float norm_pos_1_in_cand = pos_1_in_cand.norm();
            const float norm_pos_1_in_curr = pos_1_in_curr.norm();
            const float cos_parallax = pos_1_in_cand.dot(pos_1_in_curr) / (norm_pos_1_in_cand * norm_pos_1_in_curr);
            // = cos(0.5deg)
            constexpr float cos_parallax_thr = 0.99996192306;
            const bool parallax_is_small = cos_parallax_thr < cos_parallax;
            if (!parallax_is_small) {
                continue;
            }
            scales.push_back(norm_pos_1_in_curr / norm_pos_1_in_cand);
        }
        if (scales.size() < 1) {
            spdlog::debug("not enough scale references {}", scales.size());
            continue;
        }
        const Mat33_t rot_12 = rot_1w_in_cand * candidate->get_rot_cw().transpose();
        const Vec3_t trans_12 = -rot_12 * candidate->get_trans_cw() + trans_1w_in_cand;
        std::sort(scales.begin(), scales.end());
        const float scale_12 = scales[(scales.size() - 1) / 2];
        if (!std::isfinite(scale_12) || scale_12 <= 0.0f) {
            spdlog::debug("reject loop candidate {} - {}: invalid initial scale_12={}", candidate->id_, cur_keyfrm_->id_, scale_12);
            continue;
        }
        if ((min_scale_ratio_ > 0.0 && static_cast<double>(scale_12) < min_scale_ratio_)
            || (max_scale_ratio_ > 0.0 && static_cast<double>(scale_12) > max_scale_ratio_)) {
            spdlog::debug("reject loop candidate {} - {}: initial scale_12={:.3f} outside [{:.3f}, {:.3f}]",
                          candidate->id_, cur_keyfrm_->id_, scale_12, min_scale_ratio_, max_scale_ratio_);
            continue;
        }

        // perforn non-linear optimization of the estimated Sim3

        projection_matcher.match_keyframes_mutually(cur_keyfrm_, candidate, curr_match_lms_observed_in_cand,
                                                    scale_12, rot_12, trans_12, 7.5);

        g2o::Sim3 g2o_sim3_12(rot_12, trans_12, scale_12);
        const auto num_optimized_inliers = transform_optimizer_.optimize(cur_keyfrm_, candidate, curr_match_lms_observed_in_cand,
                                                                         g2o_sim3_12, 10);

        // check the threshold
        if (num_optimized_inliers < num_optimized_inliers_thr_) {
            continue;
        }
        const double opt_scale = g2o_sim3_12.scale();
        if (!std::isfinite(opt_scale) || opt_scale <= 0.0) {
            spdlog::debug("reject loop candidate {} - {}: invalid optimized scale={}", candidate->id_, cur_keyfrm_->id_, opt_scale);
            continue;
        }
        if ((min_scale_ratio_ > 0.0 && opt_scale < min_scale_ratio_)
            || (max_scale_ratio_ > 0.0 && opt_scale > max_scale_ratio_)) {
            spdlog::debug("reject loop candidate {} - {}: optimized scale={:.3f} outside [{:.3f}, {:.3f}]",
                          candidate->id_, cur_keyfrm_->id_, opt_scale, min_scale_ratio_, max_scale_ratio_);
            continue;
        }

        spdlog::debug("found loop candidate via nonlinear Sim3 optimization: keyframe {} - keyframe {} (num_optimized_inliers: {})", candidate->id_, cur_keyfrm_->id_, num_optimized_inliers);

        selected_candidate = candidate;
        // convert the estimated Sim3 from "candidate -> current" to "world -> current"
        // this Sim3 indicates the correct camera pose oof the current keyframe after loop correction
        g2o_Sim3_world_to_curr = g2o_sim3_12 * g2o::Sim3(candidate->get_rot_cw(), candidate->get_trans_cw(), 1.0);

        return true;
    }

    return false;
}

std::shared_ptr<data::keyframe> loop_detector::get_selected_candidate_keyframe() const {
    return selected_candidate_;
}

g2o::Sim3 loop_detector::get_Sim3_world_to_current() const {
    return g2o_Sim3_world_to_curr_;
}

std::vector<std::shared_ptr<data::landmark>> loop_detector::current_matched_landmarks_observed_in_candidate() const {
    return curr_match_lms_observed_in_cand_;
}

std::vector<std::shared_ptr<data::landmark>> loop_detector::current_matched_landmarks_observed_in_candidate_covisibilities() const {
    return curr_match_lms_observed_in_cand_covis_;
}

void loop_detector::set_loop_correct_keyframe_id(const unsigned int loop_correct_keyfrm_id) {
    prev_loop_correct_keyfrm_id_ = loop_correct_keyfrm_id;
    has_prev_loop_correction_ = true;
    recent_sim3_detections_.clear();
    cont_detected_keyfrm_sets_.clear();
}

void loop_detector::reset() {
    prev_loop_correct_keyfrm_id_ = 0;
    has_prev_loop_correction_ = false;
    cur_keyfrm_seq_idx_ = 0;
    skip_temporal_consistency_ = false;
    recent_sim3_detections_.clear();
    cont_detected_keyfrm_sets_.clear();
    loop_candidates_to_validate_.clear();
    cur_keyfrm_.reset();
    selected_candidate_.reset();
    curr_match_lms_observed_in_cand_.clear();
    curr_match_lms_observed_in_cand_covis_.clear();
}

} // namespace module
} // namespace stella_vslam
