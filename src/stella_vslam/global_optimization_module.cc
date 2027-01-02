#include "stella_vslam/global_optimization_module.h"
#include "stella_vslam/mapping_module.h"
#include "stella_vslam/tracking_module.h"
#include "stella_vslam/data/bow_database.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/data/marker.h"
#include "stella_vslam/data/map_database.h"
#include "stella_vslam/match/fuse.h"
#include "stella_vslam/optimize/global_bundle_adjuster.h"
#include "stella_vslam/util/converter.h"
#include "stella_vslam/util/yaml.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

#include <spdlog/spdlog.h>

namespace stella_vslam {

global_optimization_module::global_optimization_module(data::map_database* map_db, data::bow_database* bow_db,
                                                       data::bow_vocabulary* bow_vocab, const YAML::Node& yaml_node,
                                                       const bool fix_scale,
                                                       const match::scale_distance_filter& scale_dist_filter,
                                                       const match::distance_thresholds& desc_dist_thrs)
    : loop_detector_(new module::loop_detector(bow_db, bow_vocab, util::yaml_optional_ref(yaml_node, "LoopDetector"), fix_scale, scale_dist_filter, desc_dist_thrs)),
      loop_bundle_adjuster_(new module::loop_bundle_adjuster(
          map_db,
          util::yaml_optional_ref(yaml_node, "GlobalOptimizer")["num_iter"].as<unsigned int>(10),
          util::yaml_optional_ref(yaml_node, "GlobalOptimizer")["use_huber_kernel"].as<bool>(false),
          util::yaml_optional_ref(yaml_node, "GlobalOptimizer")["verbose"].as<bool>(false))),
      map_db_(map_db),
      bow_db_(bow_db),
      graph_optimizer_(new optimize::graph_optimizer(util::yaml_optional_ref(yaml_node, "GraphOptimizer"), fix_scale)),
      thr_neighbor_keyframes_(util::yaml_optional_ref(yaml_node, "GlobalOptimizer")["thr_neighbor_keyframes"].as<unsigned int>(15)),
      min_neighbor_keyframes_(util::yaml_optional_ref(yaml_node, "GlobalOptimizer")["min_neighbor_keyframes"].as<unsigned int>(0)),
      fuse_margin_(util::yaml_optional_ref(yaml_node, "GlobalOptimizer")["fuse_margin"].as<float>(4.0f)),
      fuse_min_viewing_cos_(util::yaml_optional_ref(yaml_node, "GlobalOptimizer")["fuse_min_viewing_cos"].as<float>(0.5f)),
      use_huber_kernel_(util::yaml_optional_ref(yaml_node, "GlobalOptimizer")["use_huber_kernel"].as<bool>(false)),
      query_lag_keyframes_(util::yaml_optional_ref(yaml_node, "LoopDetector")["query_lag_keyframes"].as<unsigned int>(0)),
      scale_dist_filter_(scale_dist_filter),
      desc_dist_thrs_(desc_dist_thrs) {
    const auto global_opt_node = util::yaml_optional_ref(yaml_node, "GlobalOptimizer");
    const auto refine_node = util::yaml_optional_ref(global_opt_node, "post_ba_refinement");
    enable_post_ba_refinement_ = refine_node["enabled"].as<bool>(false);
    refine_max_spatial_dist_ = refine_node["max_spatial_dist"].as<double>(5.0);
    refine_max_neighbors_per_kf_ = refine_node["max_neighbors_per_kf"].as<unsigned int>(10);
    refine_skip_shared_lms_thr_ = refine_node["skip_shared_lms_thr"].as<unsigned int>(100);
    refine_fuse_margin_ = refine_node["fuse_margin"].as<float>(6.0f);
    refine_min_viewing_cos_ = refine_node["min_viewing_cos"].as<float>(0.0f);
    refine_run_final_ba_ = refine_node["run_final_ba"].as<bool>(true);
    refine_final_ba_num_iter_ = refine_node["final_ba_num_iter"].as<unsigned int>(5);
    refine_cull_redundant_kfs_ = refine_node["cull_redundant_kfs"].as<bool>(false);
    spdlog::debug("CONSTRUCT: global_optimization_module");
}

global_optimization_module::~global_optimization_module() {
    abort_loop_BA();
    if (thread_for_loop_BA_) {
        thread_for_loop_BA_->join();
    }
    spdlog::debug("DESTRUCT: global_optimization_module");
}

void global_optimization_module::set_tracking_module(tracking_module* tracker) {
    tracker_ = tracker;
}

void global_optimization_module::set_mapping_module(mapping_module* mapper) {
    mapper_ = mapper;
    loop_bundle_adjuster_->set_mapping_module(mapper);
}

void global_optimization_module::enable_loop_detector() {
    spdlog::info("enable loop detector");
    loop_detector_->enable_loop_detector();
}

void global_optimization_module::disable_loop_detector() {
    spdlog::info("disable loop detector");
    loop_detector_->disable_loop_detector();
}

bool global_optimization_module::loop_detector_is_enabled() const {
    return loop_detector_->is_enabled();
}

bool global_optimization_module::request_loop_closure(unsigned int keyfrm1_id, unsigned int keyfrm2_id) {
    std::lock_guard<std::mutex> lock(mtx_loop_closure_request_);
    if (loop_closure_is_requested_) {
        spdlog::warn("Can not process new loop closure request while previous was not finished");
        return false;
    }
    loop_closure_is_requested_ = true;
    loop_closure_request_.keyfrm1_id_ = keyfrm1_id;
    loop_closure_request_.keyfrm2_id_ = keyfrm2_id;
    return true;
}

bool global_optimization_module::loop_closure_is_requested() {
    std::lock_guard<std::mutex> lock(mtx_loop_closure_request_);
    return loop_closure_is_requested_;
}

loop_closure_request& global_optimization_module::get_loop_closure_request() {
    std::lock_guard<std::mutex> lock(mtx_loop_closure_request_);
    return loop_closure_request_;
}

void global_optimization_module::finish_loop_closure_request() {
    std::lock_guard<std::mutex> lock(mtx_loop_closure_request_);
    loop_closure_is_requested_ = false;
}

bool global_optimization_module::loop_closure(const loop_closure_request& request) {
    {
        std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);
        unsigned int curr_keyfrm_id = std::max(request.keyfrm1_id_, request.keyfrm2_id_);
        unsigned int candidate_keyfrm_id = std::min(request.keyfrm1_id_, request.keyfrm2_id_);
        // not to be removed during loop detection and correction
        cur_keyfrm_ = map_db_->get_keyframe(curr_keyfrm_id);
        if (cur_keyfrm_ == nullptr) {
            spdlog::info("keyframe {} not found", curr_keyfrm_id);
            finish_loop_closure_request();
            return false;
        }
        cur_keyfrm_->set_not_to_be_erased();
        loop_detector_->set_current_keyframe(cur_keyfrm_);
        auto candidate_keyfrm = map_db_->get_keyframe(candidate_keyfrm_id);
        if (candidate_keyfrm == nullptr) {
            spdlog::info("candidate keyframe {} not found", candidate_keyfrm_id);
            cur_keyfrm_->set_to_be_erased();
            finish_loop_closure_request();
            return false;
        }
        loop_detector_->add_loop_candidate(candidate_keyfrm);

        // validate candidates and select ONE candidate from them
        if (!loop_detector_->validate_candidates()) {
            // could not find
            // allow the removal of the current keyframe
            cur_keyfrm_->set_to_be_erased();
            finish_loop_closure_request();
            return false;
        }
    }

    correct_loop();
    finish_loop_closure_request();
    return true;
}

void global_optimization_module::run() {
    spdlog::info("start global optimization module");

    is_terminated_ = false;

    while (true) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        // check if termination is requested
        if (terminate_is_requested()) {
            // terminate and break
            terminate();
            break;
        }

        // check if loop closure is requested
        if (loop_closure_is_requested()) {
            loop_closure(get_loop_closure_request());
        }

        // check if pause is requested
        if (pause_is_requested()) {
            // pause and wait
            pause();
            // check if termination or reset is requested during pause
            while (is_paused() && !terminate_is_requested() && !reset_is_requested()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(3));
            }
        }

        // check if reset is requested
        if (reset_is_requested()) {
            // reset and continue
            reset();
            continue;
        }

        // dequeue the keyframe from the queue -> cur_keyfrm_ (with optional lag when loop detector is enabled)
        {
            std::lock_guard<std::mutex> lock(mtx_keyfrm_queue_);
            // Prune culled keyframes so they do not shrink the effective lag window or stall draining
            keyfrms_queue_.remove_if([](const std::shared_ptr<data::keyframe>& kf) {
                return !kf || kf->will_be_erased();
            });
            const size_t min_queue_size = loop_detector_->is_enabled()
                                              ? static_cast<size_t>(query_lag_keyframes_) + 1
                                              : 1;
            if (keyfrms_queue_.size() < min_queue_size) {
                continue;
            }
            cur_keyfrm_ = keyfrms_queue_.front();
            keyfrms_queue_.pop_front();
        }

        {
            std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);
            if (cur_keyfrm_->will_be_erased()) {
                continue;
            }
            // not to be removed during loop detection and correction
            cur_keyfrm_->set_not_to_be_erased();

            // pass the current keyframe to the loop detector
            loop_detector_->set_current_keyframe(cur_keyfrm_);

            // detect some loop candidate with BoW
            if (!loop_detector_->detect_loop_candidates()) {
                // could not find
                // allow the removal of the current keyframe
                cur_keyfrm_->set_to_be_erased();
                continue;
            }

            // validate candidates and select ONE candidate from them
            if (!loop_detector_->validate_candidates()) {
                // could not find
                // allow the removal of the current keyframe
                cur_keyfrm_->set_to_be_erased();
                continue;
            }
        }

        correct_loop();
    }

    spdlog::info("terminate global optimization module");
}

void global_optimization_module::queue_keyframe(const std::shared_ptr<data::keyframe>& keyfrm) {
    {
        std::lock_guard<std::mutex> lock(mtx_keyfrm_queue_);
        keyfrms_queue_.push_back(keyfrm);
    }
    // Register in bow_db_ immediately when lagged loop checking is enabled so relocalization
    // does not lose visibility of the most recent query_lag_keyframes_ keyframes (e.g., on stop/lost).
    if (query_lag_keyframes_ > 0 && bow_db_ && keyfrm && !keyfrm->will_be_erased()) {
        bow_db_->add_keyframe(keyfrm);
    }
}

void global_optimization_module::correct_loop() {
    auto final_candidate_keyfrm = loop_detector_->get_selected_candidate_keyframe();

    spdlog::info("detect loop: keyframe {} - keyframe {}", final_candidate_keyfrm->id_, cur_keyfrm_->id_);

    if (cur_keyfrm_->graph_node_->get_spanning_root() != final_candidate_keyfrm->graph_node_->get_spanning_root()) {
        spdlog::warn("The feature to merge two spanning trees has not yet been implemented.");
        return;
    }

    // 0. pre-processing

    // 0-1. stop the mapping module and the previous loop bundle adjuster

    // pause the mapping module
    SPDLOG_TRACE("global_optimization_module: pause the mapping module");
    auto future_pause = mapper_->async_pause();
    // abort the previous loop bundle adjuster
    if (thread_for_loop_BA_ || loop_bundle_adjuster_->is_running()) {
        SPDLOG_TRACE("global_optimization_module: abort loop bundle adjustment");
        abort_loop_BA();
    }
    // wait till the mapping module pauses
    future_pause.get();

    // 1. compute the Sim3 of the covisibilities of the current keyframe whose Sim3 is already estimated by the loop detector
    //    then, the covisibilities are moved to the corrected positions
    //    finally, landmarks observed in them are also moved to the correct position using the camera poses before and after camera pose correction

    SPDLOG_TRACE("global_optimization_module: compute the Sim3 of the covisibilities of the current keyframe whose Sim3 is already estimated by the loop detector");
    // acquire the covisibilities of the current keyframe
    std::vector<std::shared_ptr<data::keyframe>> curr_neighbors = cur_keyfrm_->graph_node_->get_covisibilities_over_min_num_shared_lms(thr_neighbor_keyframes_);
    if (min_neighbor_keyframes_ > 0 && curr_neighbors.size() < min_neighbor_keyframes_) {
        curr_neighbors = cur_keyfrm_->graph_node_->get_top_n_covisibilities(min_neighbor_keyframes_);
    }
    curr_neighbors.push_back(cur_keyfrm_);

    // Sim3 camera poses BEFORE loop correction
    module::keyframe_Sim3_pairs_t Sim3s_nw_before_correction;
    // Sim3 camera poses AFTER loop correction
    module::keyframe_Sim3_pairs_t Sim3s_nw_after_correction;

    std::unordered_map<unsigned int, unsigned int> found_lm_to_ref_keyfrm_id;
    const auto g2o_Sim3_cw_after_correction = loop_detector_->get_Sim3_world_to_current();
    {
        std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);

        // camera pose of the current keyframe BEFORE loop correction
        const Mat44_t cam_pose_wc_before_correction = cur_keyfrm_->get_pose_wc();

        // compute Sim3s BEFORE loop correction
        Sim3s_nw_before_correction = get_Sim3s_before_loop_correction(curr_neighbors);
        // compute Sim3s AFTER loop correction
        Sim3s_nw_after_correction = get_Sim3s_after_loop_correction(cam_pose_wc_before_correction, g2o_Sim3_cw_after_correction, curr_neighbors);

        // correct covibisibility landmark positions
        correct_covisibility_landmarks(Sim3s_nw_before_correction, Sim3s_nw_after_correction, found_lm_to_ref_keyfrm_id);
        // correct covisibility keyframe camera poses
        correct_covisibility_keyframes(Sim3s_nw_after_correction);
    }

    // 2. resolve duplications of landmarks caused by loop fusion

    SPDLOG_TRACE("global_optimization_module: resolve duplications of landmarks caused by loop fusion");
    const auto curr_match_lms_observed_in_cand = loop_detector_->current_matched_landmarks_observed_in_candidate();
    replace_duplicated_landmarks(final_candidate_keyfrm, curr_match_lms_observed_in_cand, Sim3s_nw_after_correction);

    // 3. extract the new connections created after loop fusion

    SPDLOG_TRACE("global_optimization_module: extract the new connections created after loop fusion");
    const auto new_connections = extract_new_connections(curr_neighbors);

    // 4. pose graph optimization

    SPDLOG_TRACE("global_optimization_module: pose graph optimization");
    graph_optimizer_->optimize(final_candidate_keyfrm, cur_keyfrm_, Sim3s_nw_before_correction, Sim3s_nw_after_correction, new_connections, found_lm_to_ref_keyfrm_id);

    // add a loop edge
    final_candidate_keyfrm->graph_node_->add_loop_edge(cur_keyfrm_);
    cur_keyfrm_->graph_node_->add_loop_edge(final_candidate_keyfrm);

    // 5. launch loop BA

    SPDLOG_TRACE("global_optimization_module: wait for loop BA");
    while (loop_bundle_adjuster_->is_running()) {
        std::this_thread::sleep_for(std::chrono::microseconds(1000));
    }
    if (thread_for_loop_BA_) {
        SPDLOG_TRACE("global_optimization_module: wait for last loop BA");
        thread_for_loop_BA_->join();
        thread_for_loop_BA_.reset(nullptr);
    }
    SPDLOG_TRACE("global_optimization_module: launch loop BA");
    const auto loop_keyfrm = cur_keyfrm_;
    if (enable_post_ba_refinement_) {
        post_ba_refinement_running_ = true;
    }
    thread_for_loop_BA_ = std::unique_ptr<std::thread>(new std::thread([this, loop_keyfrm]() {
        loop_bundle_adjuster_->optimize(loop_keyfrm);
        if (enable_post_ba_refinement_) {
            refine_map_impl();
            post_ba_refinement_running_ = false;
        }
    }));

    // 6. post-processing

    SPDLOG_TRACE("global_optimization_module: resume the mapping module");
    // resume the mapping module
    mapper_->resume();

    // set the loop fusion information to the loop detector
    loop_detector_->set_loop_correct_keyframe_id(cur_keyfrm_->id_);
}

module::keyframe_Sim3_pairs_t global_optimization_module::get_Sim3s_before_loop_correction(const std::vector<std::shared_ptr<data::keyframe>>& neighbors) const {
    module::keyframe_Sim3_pairs_t Sim3s_nw_before_loop_correction;

    for (const auto& neighbor : neighbors) {
        // camera pose of `neighbor` BEFORE loop correction
        const Mat44_t cam_pose_nw = neighbor->get_pose_cw();
        // create Sim3 from SE3
        const Mat33_t& rot_nw = cam_pose_nw.block<3, 3>(0, 0);
        const Vec3_t& trans_nw = cam_pose_nw.block<3, 1>(0, 3);
        const g2o::Sim3 Sim3_nw_before_correction(rot_nw, trans_nw, 1.0);
        Sim3s_nw_before_loop_correction[neighbor] = Sim3_nw_before_correction;
    }

    return Sim3s_nw_before_loop_correction;
}

module::keyframe_Sim3_pairs_t global_optimization_module::get_Sim3s_after_loop_correction(const Mat44_t& cam_pose_wc_before_correction,
                                                                                          const g2o::Sim3& g2o_Sim3_cw_after_correction,
                                                                                          const std::vector<std::shared_ptr<data::keyframe>>& neighbors) const {
    module::keyframe_Sim3_pairs_t Sim3s_nw_after_loop_correction;

    for (auto neighbor : neighbors) {
        // camera pose of `neighbor` BEFORE loop correction
        const Mat44_t cam_pose_nw_before_correction = neighbor->get_pose_cw();
        // create the relative Sim3 from the current to `neighbor`
        const Mat44_t cam_pose_nc = cam_pose_nw_before_correction * cam_pose_wc_before_correction;
        const Mat33_t& rot_nc = cam_pose_nc.block<3, 3>(0, 0);
        const Vec3_t& trans_nc = cam_pose_nc.block<3, 1>(0, 3);
        const g2o::Sim3 Sim3_nc(rot_nc, trans_nc, 1.0);
        // compute the camera poses AFTER loop correction of the neighbors
        const g2o::Sim3 Sim3_nw_after_correction = Sim3_nc * g2o_Sim3_cw_after_correction;
        Sim3s_nw_after_loop_correction[neighbor] = Sim3_nw_after_correction;
    }

    return Sim3s_nw_after_loop_correction;
}

void global_optimization_module::correct_covisibility_landmarks(const module::keyframe_Sim3_pairs_t& Sim3s_nw_before_correction,
                                                                const module::keyframe_Sim3_pairs_t& Sim3s_nw_after_correction,
                                                                std::unordered_map<unsigned int, unsigned int>& found_lm_to_ref_keyfrm_id) const {
    for (const auto& t : Sim3s_nw_after_correction) {
        auto neighbor = t.first;
        // neighbor->world AFTER loop correction
        const auto Sim3_wn_after_correction = t.second.inverse();
        // world->neighbor BEFORE loop correction
        const auto& Sim3_nw_before_correction = Sim3s_nw_before_correction.at(neighbor);

        const auto ngh_landmarks = neighbor->get_landmarks();
        for (const auto& lm : ngh_landmarks) {
            if (!lm) {
                continue;
            }
            if (lm->will_be_erased()) {
                continue;
            }

            // avoid duplication
            if (found_lm_to_ref_keyfrm_id.count(lm->id_)) {
                continue;
            }
            // record the reference keyframe used in loop fusion of landmarks
            found_lm_to_ref_keyfrm_id[lm->id_] = neighbor->id_;

            // correct position of `lm`
            const Vec3_t pos_w_before_correction = lm->get_pos_in_world();
            const Vec3_t pos_w_after_correction = Sim3_wn_after_correction.map(Sim3_nw_before_correction.map(pos_w_before_correction));
            lm->set_pos_in_world(pos_w_after_correction);
            // update geometry
            lm->update_mean_normal_and_obs_scale_variance();
        }
    }
}

void global_optimization_module::correct_covisibility_keyframes(const module::keyframe_Sim3_pairs_t& Sim3s_nw_after_correction) const {
    for (const auto& t : Sim3s_nw_after_correction) {
        auto neighbor = t.first;
        const auto Sim3_nw_after_correction = t.second;

        const auto s_nw = Sim3_nw_after_correction.scale();
        const Mat33_t rot_nw = Sim3_nw_after_correction.rotation().toRotationMatrix();
        const Vec3_t trans_nw = Sim3_nw_after_correction.translation() / s_nw;
        const Mat44_t cam_pose_nw = util::converter::to_eigen_pose(rot_nw, trans_nw);
        neighbor->set_pose_cw(cam_pose_nw);
    }
}

void global_optimization_module::replace_duplicated_landmarks(const std::shared_ptr<data::keyframe>& cand_keyfrm,
                                                              const std::vector<std::shared_ptr<data::landmark>>& curr_match_lms_observed_in_cand,
                                                              const module::keyframe_Sim3_pairs_t& Sim3s_nw_after_correction) const {
    nondeterministic::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>> replaced_lms;
    // resolve duplications of landmarks between the current keyframe and the loop candidate
    {
        std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);

        for (unsigned int idx = 0; idx < cur_keyfrm_->frm_obs_.undist_keypts_.size(); ++idx) {
            auto curr_match_lm_in_cand = curr_match_lms_observed_in_cand.at(idx);
            if (!curr_match_lm_in_cand) {
                continue;
            }
            if (curr_match_lm_in_cand->will_be_erased()) {
                continue;
            }

            if (curr_match_lm_in_cand->is_observed_in_keyframe(cur_keyfrm_)) {
                cur_keyfrm_->erase_landmark(curr_match_lm_in_cand);
                curr_match_lm_in_cand->erase_observation(map_db_, cur_keyfrm_);
            }

            const auto& lm_in_curr = cur_keyfrm_->get_landmark(idx);
            if (lm_in_curr) {
                // if the landmark corresponding `idx` exists,
                // replace it with `curr_match_lm_in_cand` (observed in the candidate)
                if (lm_in_curr->id_ != curr_match_lm_in_cand->id_) {
                    replaced_lms[lm_in_curr] = curr_match_lm_in_cand;
                    lm_in_curr->replace(curr_match_lm_in_cand, map_db_);
                    if (!curr_match_lm_in_cand->has_representative_descriptor()) {
                        curr_match_lm_in_cand->compute_descriptor();
                    }
                    if (!curr_match_lm_in_cand->has_valid_prediction_parameters()) {
                        curr_match_lm_in_cand->update_mean_normal_and_obs_scale_variance();
                    }
                }
            }
            else {
                // if landmark corresponding `idx` does not exists,
                // add association between the current keyframe and `curr_match_lm_in_cand`
                curr_match_lm_in_cand->connect_to_keyframe(cur_keyfrm_, idx);
                curr_match_lm_in_cand->update_mean_normal_and_obs_scale_variance();
                curr_match_lm_in_cand->compute_descriptor();
            }
        }
    }

    // resolve duplications of landmarks between the current keyframe and the candidates of the loop candidate
    auto curr_match_lms_observed_in_cand_covis = loop_detector_->current_matched_landmarks_observed_in_candidate_covisibilities();
    match::fuse fuse_matcher(0.8, scale_dist_filter_, desc_dist_thrs_, fuse_min_viewing_cos_);
    for (const auto& t : Sim3s_nw_after_correction) {
        auto neighbor = t.first;
        const Mat44_t Sim3_nw_after_correction = util::converter::to_eigen_mat(t.second);

        // reproject the landmarks observed in the current keyframe to the neighbor,
        // then search duplication of the landmarks
        std::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>> duplicated_lms_in_keyfrm;
        std::unordered_map<unsigned int, std::shared_ptr<data::landmark>> new_connections;
        // Convert Sim3 into SE3
        const Mat33_t s_rot_cw = Sim3_nw_after_correction.block<3, 3>(0, 0);
        const auto s_cw = std::sqrt(s_rot_cw.block<1, 3>(0, 0).dot(s_rot_cw.block<1, 3>(0, 0)));
        const Mat33_t rot_cw = s_rot_cw / s_cw;
        const Vec3_t trans_cw = Sim3_nw_after_correction.block<3, 1>(0, 3) / s_cw;
        fuse_matcher.detect_duplication(neighbor, rot_cw, trans_cw, curr_match_lms_observed_in_cand_covis, fuse_margin_, duplicated_lms_in_keyfrm, new_connections);

        std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);

        for (const auto& best_idx_lm : new_connections) {
            const auto& best_idx = best_idx_lm.first;
            auto lm = best_idx_lm.second;
            while (replaced_lms.count(lm)) {
                lm = replaced_lms[lm];
            }
            if (!lm || lm->will_be_erased() || neighbor->get_landmark(best_idx) || lm->is_observed_in_keyframe(neighbor)) {
                continue;
            }
            lm->connect_to_keyframe(neighbor, best_idx);
            lm->update_mean_normal_and_obs_scale_variance();
            lm->compute_descriptor();
        }

        // if any landmark duplication is found, replace it
        for (const auto& lms_pair : duplicated_lms_in_keyfrm) {
            auto lm_to_replace = lms_pair.first;
            auto lm_in_neighbor = lms_pair.second;
            while (replaced_lms.count(lm_to_replace)) {
                lm_to_replace = replaced_lms[lm_to_replace];
            }
            while (replaced_lms.count(lm_in_neighbor)) {
                lm_in_neighbor = replaced_lms[lm_in_neighbor];
            }
            if (!lm_to_replace || !lm_in_neighbor || lm_to_replace->will_be_erased() || lm_in_neighbor->will_be_erased()) {
                continue;
            }
            if (lm_to_replace->id_ != lm_in_neighbor->id_) {
                replaced_lms[lm_to_replace] = lm_in_neighbor;
                lm_to_replace->replace(lm_in_neighbor, map_db_);
                if (!lm_in_neighbor->has_representative_descriptor()) {
                    lm_in_neighbor->compute_descriptor();
                }
                if (!lm_in_neighbor->has_valid_prediction_parameters()) {
                    lm_in_neighbor->update_mean_normal_and_obs_scale_variance();
                }
            }
        }
    }

    // Bidirectional loop fusion (L-2): also project landmarks observed in curr_neighbors into cand_keyfrm & its covisibilities
    if (cand_keyfrm) {
        std::unordered_set<std::shared_ptr<data::landmark>> curr_neighbor_lms;
        for (const auto& t : Sim3s_nw_after_correction) {
            for (const auto& lm : t.first->get_landmarks()) {
                if (lm && !lm->will_be_erased()) {
                    curr_neighbor_lms.insert(lm);
                }
            }
        }
        auto cand_neighbors = cand_keyfrm->graph_node_->get_covisibilities_over_min_num_shared_lms(thr_neighbor_keyframes_);
        if (min_neighbor_keyframes_ > 0 && cand_neighbors.size() < min_neighbor_keyframes_) {
            cand_neighbors = cand_keyfrm->graph_node_->get_top_n_covisibilities(min_neighbor_keyframes_);
        }
        cand_neighbors.push_back(cand_keyfrm);

        for (const auto& cand_ngh : cand_neighbors) {
            if (!cand_ngh || cand_ngh->will_be_erased()) {
                continue;
            }
            std::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>> duplicated_lms_in_cand;
            std::unordered_map<unsigned int, std::shared_ptr<data::landmark>> new_connections;
            const Mat33_t rot_cw = cand_ngh->get_rot_cw();
            const Vec3_t trans_cw = cand_ngh->get_trans_cw();
            fuse_matcher.detect_duplication(cand_ngh, rot_cw, trans_cw, curr_neighbor_lms, fuse_margin_, duplicated_lms_in_cand, new_connections);

            std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);
            for (const auto& best_idx_lm : new_connections) {
                const auto& best_idx = best_idx_lm.first;
                auto lm = best_idx_lm.second;
                while (replaced_lms.count(lm)) {
                    lm = replaced_lms[lm];
                }
                if (!lm || lm->will_be_erased() || cand_ngh->get_landmark(best_idx) || lm->is_observed_in_keyframe(cand_ngh)) {
                    continue;
                }
                lm->connect_to_keyframe(cand_ngh, best_idx);
                if (!lm->has_valid_prediction_parameters()) {
                    lm->update_mean_normal_and_obs_scale_variance();
                }
                if (!lm->has_representative_descriptor()) {
                    lm->compute_descriptor();
                }
            }
            for (const auto& lms_pair : duplicated_lms_in_cand) {
                auto lm_a = lms_pair.first;
                auto lm_b = lms_pair.second;
                while (replaced_lms.count(lm_a)) {
                    lm_a = replaced_lms[lm_a];
                }
                while (replaced_lms.count(lm_b)) {
                    lm_b = replaced_lms[lm_b];
                }
                if (!lm_a || !lm_b || lm_a->will_be_erased() || lm_b->will_be_erased() || lm_a->id_ == lm_b->id_) {
                    continue;
                }
                if (lm_a->num_observations() > lm_b->num_observations()) {
                    std::swap(lm_a, lm_b);
                }
                replaced_lms[lm_a] = lm_b;
                lm_a->replace(lm_b, map_db_);
                if (!lm_b->has_representative_descriptor()) {
                    lm_b->compute_descriptor();
                }
                if (!lm_b->has_valid_prediction_parameters()) {
                    lm_b->update_mean_normal_and_obs_scale_variance();
                }
            }
        }
    }

    tracker_->replace_landmarks_in_last_frm(replaced_lms);
}

auto global_optimization_module::extract_new_connections(const std::vector<std::shared_ptr<data::keyframe>>& covisibilities) const
    -> std::map<std::shared_ptr<data::keyframe>, std::set<std::shared_ptr<data::keyframe>>> {
    std::map<std::shared_ptr<data::keyframe>, std::set<std::shared_ptr<data::keyframe>>> new_connections;

    for (auto covisibility : covisibilities) {
        // acquire neighbors BEFORE loop fusion (because update_connections() is not called yet)
        const auto neighbors_before_update = covisibility->graph_node_->get_covisibilities();

        // call update_connections()
        covisibility->graph_node_->update_connections(map_db_->get_min_num_shared_lms());
        // acquire neighbors AFTER loop fusion
        new_connections[covisibility] = covisibility->graph_node_->get_connected_keyframes();

        // remove covisibilities
        for (const auto& keyfrm_to_erase : covisibilities) {
            new_connections.at(covisibility).erase(keyfrm_to_erase);
        }
        // remove nighbors before loop fusion
        for (const auto& keyfrm_to_erase : neighbors_before_update) {
            new_connections.at(covisibility).erase(keyfrm_to_erase);
        }
    }

    return new_connections;
}

std::shared_future<void> global_optimization_module::async_reset() {
    std::lock_guard<std::mutex> lock(mtx_reset_);
    reset_is_requested_ = true;
    if (!future_reset_.valid()) {
        future_reset_ = promise_reset_.get_future().share();
    }
    return future_reset_;
}

bool global_optimization_module::reset_is_requested() const {
    std::lock_guard<std::mutex> lock(mtx_reset_);
    return reset_is_requested_;
}

void global_optimization_module::reset() {
    std::lock_guard<std::mutex> lock(mtx_reset_);
    spdlog::info("reset global optimization module");
    {
        std::lock_guard<std::mutex> lock_queue(mtx_keyfrm_queue_);
        keyfrms_queue_.clear();
    }
    cur_keyfrm_.reset();
    loop_detector_->reset();
    reset_is_requested_ = false;
    promise_reset_.set_value();
    promise_reset_ = std::promise<void>();
    future_reset_ = std::shared_future<void>();
}

std::shared_future<void> global_optimization_module::async_pause() {
    std::lock_guard<std::mutex> lock1(mtx_pause_);
    pause_is_requested_ = true;
    if (!future_pause_.valid()) {
        future_pause_ = promise_pause_.get_future().share();
    }
    return future_pause_;
}

bool global_optimization_module::pause_is_requested() const {
    std::lock_guard<std::mutex> lock(mtx_pause_);
    return pause_is_requested_;
}

bool global_optimization_module::is_paused() const {
    std::lock_guard<std::mutex> lock(mtx_pause_);
    return is_paused_;
}

void global_optimization_module::pause() {
    std::lock_guard<std::mutex> lock(mtx_pause_);
    spdlog::info("pause global optimization module");
    is_paused_ = true;
    promise_pause_.set_value();
    promise_pause_ = std::promise<void>();
    future_pause_ = std::shared_future<void>();
}

void global_optimization_module::resume() {
    std::lock_guard<std::mutex> lock1(mtx_pause_);
    std::lock_guard<std::mutex> lock2(mtx_terminate_);

    // if it has been already terminated, cannot resume
    if (is_terminated_) {
        return;
    }

    is_paused_ = false;
    pause_is_requested_ = false;

    spdlog::info("resume global optimization module");
}

std::shared_future<void> global_optimization_module::async_terminate() {
    std::lock_guard<std::mutex> lock(mtx_terminate_);
    terminate_is_requested_ = true;
    if (!future_terminate_.valid()) {
        future_terminate_ = promise_terminate_.get_future().share();
    }
    return future_terminate_;
}

bool global_optimization_module::is_terminated() const {
    std::lock_guard<std::mutex> lock(mtx_terminate_);
    return is_terminated_;
}

bool global_optimization_module::terminate_is_requested() const {
    std::lock_guard<std::mutex> lock(mtx_terminate_);
    return terminate_is_requested_;
}

void global_optimization_module::terminate() {
    std::lock_guard<std::mutex> lock(mtx_terminate_);
    is_terminated_ = true;
    promise_terminate_.set_value();
    promise_terminate_ = std::promise<void>();
    future_terminate_ = std::shared_future<void>();
}

bool global_optimization_module::loop_BA_is_running() const {
    return loop_bundle_adjuster_->is_running();
}

bool global_optimization_module::is_loop_closure_running() const {
    std::lock_guard<std::mutex> lock(mtx_loop_closure_request_);
    return loop_closure_is_requested_ || loop_bundle_adjuster_->is_running() || post_ba_refinement_running_.load();
}

void global_optimization_module::refine_map() {
    while (loop_bundle_adjuster_->is_running()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (thread_for_loop_BA_) {
        thread_for_loop_BA_->join();
        thread_for_loop_BA_.reset(nullptr);
    }
    post_ba_refinement_running_ = true;
    refine_map_impl();
    post_ba_refinement_running_ = false;
}

void global_optimization_module::refine_map_impl() {
    spdlog::info("[REFINE_MAP] start post-LC spatial map refinement (max_dist={:.1f}m, max_nbrs={}, margin={:.1f}, min_cos={:.2f})",
                 refine_max_spatial_dist_, refine_max_neighbors_per_kf_,
                 refine_fuse_margin_, refine_min_viewing_cos_);

    const bool was_mapper_paused = mapper_->is_paused();
    if (!was_mapper_paused) {
        auto future_pause = mapper_->async_pause();
        future_pause.get();
    }

    uint64_t num_pairs_checked = 0;
    uint64_t num_merged_dups = 0;
    uint64_t num_new_obs = 0;
    std::vector<std::shared_ptr<data::keyframe>> valid_keyfrms;

    {
        std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);
        const auto all_keyfrms = map_db_->get_all_keyframes();
        valid_keyfrms.reserve(all_keyfrms.size());
        for (const auto& kf : all_keyfrms) {
            if (kf && !kf->will_be_erased()) {
                valid_keyfrms.push_back(kf);
            }
        }
        std::sort(valid_keyfrms.begin(), valid_keyfrms.end(),
                  [](const std::shared_ptr<data::keyframe>& a, const std::shared_ptr<data::keyframe>& b) {
                      return a->id_ < b->id_;
                  });

        const size_t n = valid_keyfrms.size();
        if (n < 2) {
            if (!was_mapper_paused) {
                mapper_->resume();
            }
            return;
        }

        // Build 3D spatial voxel hash grid
        const double cell_size = std::max(0.5, refine_max_spatial_dist_);
        const double max_dist_sq = refine_max_spatial_dist_ * refine_max_spatial_dist_;
        auto voxel_key = [](int64_t gx, int64_t gy, int64_t gz) -> uint64_t {
            return (static_cast<uint64_t>(gx) * 73856093ULL)
                   ^ (static_cast<uint64_t>(gy) * 19349663ULL)
                   ^ (static_cast<uint64_t>(gz) * 83492791ULL);
        };

        std::vector<Vec3_t> positions(n);
        std::unordered_map<uint64_t, std::vector<size_t>> grid;
        grid.reserve(n * 2);
        for (size_t i = 0; i < n; ++i) {
            positions[i] = valid_keyfrms[i]->get_trans_wc();
            const auto gx = static_cast<int64_t>(std::floor(positions[i].x() / cell_size));
            const auto gy = static_cast<int64_t>(std::floor(positions[i].y() / cell_size));
            const auto gz = static_cast<int64_t>(std::floor(positions[i].z() / cell_size));
            grid[voxel_key(gx, gy, gz)].push_back(i);
        }

        // Collect spatially close, weakly-connected KF pairs (i < j)
        std::vector<std::pair<size_t, size_t>> candidate_pairs;
        for (size_t i = 0; i < n; ++i) {
            const auto& kf_a = valid_keyfrms[i];
            const auto gx0 = static_cast<int64_t>(std::floor(positions[i].x() / cell_size));
            const auto gy0 = static_cast<int64_t>(std::floor(positions[i].y() / cell_size));
            const auto gz0 = static_cast<int64_t>(std::floor(positions[i].z() / cell_size));

            std::vector<std::pair<double, size_t>> local_nbrs;
            for (int64_t dx = -1; dx <= 1; ++dx) {
                for (int64_t dy = -1; dy <= 1; ++dy) {
                    for (int64_t dz = -1; dz <= 1; ++dz) {
                        const auto it = grid.find(voxel_key(gx0 + dx, gy0 + dy, gz0 + dz));
                        if (it == grid.end()) {
                            continue;
                        }
                        for (const size_t j : it->second) {
                            if (j <= i) {
                                continue;
                            }
                            const double d2 = (positions[j] - positions[i]).squaredNorm();
                            if (d2 > max_dist_sq) {
                                continue;
                            }
                            if (kf_a->graph_node_->get_num_shared_landmarks(valid_keyfrms[j]) >= refine_skip_shared_lms_thr_) {
                                continue;
                            }
                            local_nbrs.emplace_back(d2, j);
                        }
                    }
                }
            }
            if (local_nbrs.empty()) {
                continue;
            }
            if (local_nbrs.size() > refine_max_neighbors_per_kf_) {
                std::partial_sort(local_nbrs.begin(),
                                  local_nbrs.begin() + refine_max_neighbors_per_kf_,
                                  local_nbrs.end());
                local_nbrs.resize(refine_max_neighbors_per_kf_);
            }
            for (const auto& d2_j : local_nbrs) {
                candidate_pairs.emplace_back(i, d2_j.second);
            }
        }

        // Bidirectional match::fuse across all spatially overlapping pairs
        match::fuse fuse_matcher(0.8, scale_dist_filter_, desc_dist_thrs_, refine_min_viewing_cos_);
        nondeterministic::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>> replaced_lms;

        auto resolve_lm = [&replaced_lms](std::shared_ptr<data::landmark> lm) {
            while (lm && replaced_lms.count(lm)) {
                lm = replaced_lms[lm];
            }
            return lm;
        };

        auto fuse_one_direction = [&](const std::shared_ptr<data::keyframe>& src_kf,
                                      const std::shared_ptr<data::keyframe>& tgt_kf) {
            const auto src_lms = src_kf->get_landmarks();
            std::unordered_map<std::shared_ptr<data::landmark>, std::shared_ptr<data::landmark>> duplicated_lms;
            std::unordered_map<unsigned int, std::shared_ptr<data::landmark>> new_connections;
            const Mat33_t rot_cw = tgt_kf->get_rot_cw();
            const Vec3_t trans_cw = tgt_kf->get_trans_cw();
            fuse_matcher.detect_duplication(tgt_kf, rot_cw, trans_cw, src_lms,
                                            refine_fuse_margin_, duplicated_lms, new_connections, false);

            for (const auto& idx_lm : new_connections) {
                const unsigned int idx = idx_lm.first;
                auto lm = resolve_lm(idx_lm.second);
                if (!lm || lm->will_be_erased() || tgt_kf->get_landmark(idx) || lm->is_observed_in_keyframe(tgt_kf)) {
                    continue;
                }
                lm->connect_to_keyframe(tgt_kf, idx);
                if (!lm->has_valid_prediction_parameters()) {
                    lm->update_mean_normal_and_obs_scale_variance();
                }
                if (!lm->has_representative_descriptor()) {
                    lm->compute_descriptor();
                }
                ++num_new_obs;
            }
            for (const auto& lm_pair : duplicated_lms) {
                auto lm_drop = resolve_lm(lm_pair.first);
                auto lm_keep = resolve_lm(lm_pair.second);
                if (!lm_drop || !lm_keep || lm_drop->will_be_erased() || lm_keep->will_be_erased() || lm_drop->id_ == lm_keep->id_) {
                    continue;
                }
                if (lm_drop->num_observations() > lm_keep->num_observations()) {
                    std::swap(lm_drop, lm_keep);
                }
                replaced_lms[lm_drop] = lm_keep;
                lm_drop->replace(lm_keep, map_db_);
                if (!lm_keep->has_valid_prediction_parameters()) {
                    lm_keep->update_mean_normal_and_obs_scale_variance();
                }
                if (!lm_keep->has_representative_descriptor()) {
                    lm_keep->compute_descriptor();
                }
                ++num_merged_dups;
            }
        };

        for (const auto& p : candidate_pairs) {
            const auto& kf_a = valid_keyfrms[p.first];
            const auto& kf_b = valid_keyfrms[p.second];
            fuse_one_direction(kf_a, kf_b);
            fuse_one_direction(kf_b, kf_a);
            ++num_pairs_checked;
        }

        // Rebuild covisibility connections across the entire map
        for (const auto& kf : valid_keyfrms) {
            kf->graph_node_->update_connections(map_db_->get_min_num_shared_lms());
        }

        if (tracker_ && !replaced_lms.empty()) {
            tracker_->replace_landmarks_in_last_frm(replaced_lms);
        }
    }

    spdlog::info("[REFINE_MAP] checked {} spatial KF pairs: merged {} duplicate LMs, added {} new observations",
                 num_pairs_checked, num_merged_dups, num_new_obs);

    unsigned int num_culled_kfs = 0;
    if (refine_cull_redundant_kfs_ && mapper_) {
        num_culled_kfs = mapper_->remove_redundant_keyframes_global();
        if (num_culled_kfs > 0) {
            valid_keyfrms.erase(
                std::remove_if(valid_keyfrms.begin(), valid_keyfrms.end(),
                               [](const std::shared_ptr<data::keyframe>& kf) {
                                   return !kf || kf->will_be_erased();
                               }),
                valid_keyfrms.end());
        }
        spdlog::info("[REFINE_MAP] culled {} redundant keyframes", num_culled_kfs);
    }

    // Optional lightweight final Global BA to jointly refine fused landmarks and poses
    if (refine_run_final_ba_ && refine_final_ba_num_iter_ > 0 && (num_merged_dups > 0 || num_new_obs > 0 || num_culled_kfs > 0) && valid_keyfrms.size() >= 2) {
        const auto root_kf = valid_keyfrms.front()->graph_node_->get_spanning_root();
        if (root_kf) {
            spdlog::info("[REFINE_MAP] start final global BA ({} iters)", refine_final_ba_num_iter_);
            std::unordered_set<unsigned int> opt_kf_ids;
            std::unordered_set<unsigned int> opt_lm_ids;
            std::unordered_set<unsigned int> opt_mkr_ids;
            eigen_alloc_unord_map<unsigned int, Vec3_t> lm_pos_after;
            eigen_alloc_unord_map<unsigned int, Mat44_t> kf_pose_after;
            eigen_alloc_unord_map<unsigned int, std::array<Vec3_t, 4>> mkr_pos_after;

            const auto global_BA = optimize::global_bundle_adjuster(refine_final_ba_num_iter_, use_huber_kernel_, false);
            bool ok = global_BA.optimize(root_kf->graph_node_->get_keyframes_from_root(),
                                         opt_kf_ids, opt_lm_ids, opt_mkr_ids,
                                         lm_pos_after, kf_pose_after, mkr_pos_after);
            if (ok) {
                std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);
                for (const auto& kf : valid_keyfrms) {
                    if (opt_kf_ids.count(kf->id_)) {
                        kf->set_pose_cw(kf_pose_after.at(kf->id_));
                    }
                }
                const auto all_lms = map_db_->get_all_landmarks();
                for (const auto& lm : all_lms) {
                    if (lm && !lm->will_be_erased() && opt_lm_ids.count(lm->id_)) {
                        lm->set_pos_in_world(lm_pos_after.at(lm->id_));
                        if (!lm->has_valid_prediction_parameters()) {
                            lm->update_mean_normal_and_obs_scale_variance();
                        }
                    }
                }
                for (const auto& mkr : map_db_->get_all_markers()) {
                    if (mkr && opt_mkr_ids.count(mkr->id_)) {
                        const auto& new_corners = mkr_pos_after.at(mkr->id_);
                        for (size_t c = 0; c < 4; ++c) {
                            mkr->corners_pos_w_[c] = new_corners[c];
                        }
                    }
                }
                spdlog::info("[REFINE_MAP] finish final global BA (optimized {} KFs, {} LMs)",
                             opt_kf_ids.size(), opt_lm_ids.size());
            }
        }
    }

    if (!was_mapper_paused) {
        mapper_->resume();
    }
}

void global_optimization_module::abort_loop_BA() {
    loop_bundle_adjuster_->abort();
}

} // namespace stella_vslam
