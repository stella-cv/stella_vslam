#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/data/map_database.h"
#include "stella_vslam/module/local_map_cleaner.h"
#include "stella_vslam/util/diagnostic_counters.h"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <spdlog/spdlog.h>
#include <vector>

namespace stella_vslam {
namespace module {

local_map_cleaner::local_map_cleaner(const YAML::Node& yaml_node, data::map_database* map_db, data::bow_database* bow_db)
    : map_db_(map_db), bow_db_(bow_db),
      redundant_obs_ratio_thr_(yaml_node["redundant_obs_ratio_thr"].as<double>(0.9)),
      observed_ratio_thr_(yaml_node["observed_ratio_thr"].as<double>(0.3)),
      num_reliable_keyfrms_(yaml_node["num_reliable_keyfrms"].as<unsigned int>(2)),
      top_n_covisibilities_to_search_(yaml_node["top_n_covisibilities_to_search"].as<unsigned int>(30)),
      redundant_obs_dist_margin_(yaml_node["redundant_obs_dist_margin"].as<double>(0.0)),
      max_keyfrm_gap_dist_(yaml_node["max_keyfrm_gap_dist"].as<double>(0.0)) {
    if (!std::isfinite(redundant_obs_dist_margin_)
        || redundant_obs_dist_margin_ < 0.0
        || !std::isfinite(redundant_obs_dist_margin_ * redundant_obs_dist_margin_)) {
        spdlog::warn("Mapping: invalid redundant_obs_dist_margin ({}), falling back to 0.0", redundant_obs_dist_margin_);
        redundant_obs_dist_margin_ = 0.0;
    }
    else if (redundant_obs_dist_margin_ > 0.0 && redundant_obs_dist_margin_ < 1.0) {
        spdlog::warn("Mapping: redundant_obs_dist_margin ({}) < 1.0 requires strictly closer neighbor observations (e.g., use 1.2 for +20% tolerance)",
                     redundant_obs_dist_margin_);
    }
    if (!std::isfinite(max_keyfrm_gap_dist_)
        || max_keyfrm_gap_dist_ < 0.0
        || !std::isfinite(max_keyfrm_gap_dist_ * max_keyfrm_gap_dist_)) {
        spdlog::warn("Mapping: invalid max_keyfrm_gap_dist ({}), falling back to 0.0", max_keyfrm_gap_dist_);
        max_keyfrm_gap_dist_ = 0.0;
    }
}

void local_map_cleaner::reset() {
    fresh_landmarks_.clear();
}

unsigned int local_map_cleaner::remove_invalid_landmarks(const unsigned int cur_keyfrm_id) {
    std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);
    // states of observed landmarks
    enum class lm_state_t { Valid,
                            Invalid,
                            NotClear };

    const unsigned int fixed_kf_thr = map_db_ ? map_db_->get_fixed_keyframe_id_threshold() : 0;
    unsigned int num_removed = 0;
    auto iter = fresh_landmarks_.begin();
    while (iter != fresh_landmarks_.end()) {
        const auto& lm = *iter;

        // decide the state of lms the buffer
        auto lm_state = lm_state_t::NotClear;
        if (!lm || lm->will_be_erased()) {
            // in case `lm` is null or will be erased
            // remove `lm` from the buffer
            lm_state = lm_state_t::Valid;
        }
        else if (fixed_kf_thr > 0 && lm->first_keyfrm_id_ < fixed_kf_thr) {
            // Protect landmarks created in the fixed base map: set_fixed_keyframe_id_threshold()
            // assigns next_keyframe_id_, so base-map IDs occupy the half-open range [0, fixed_kf_thr).
            lm_state = lm_state_t::Valid;
        }
        else if (lm->get_observed_ratio() < observed_ratio_thr_) {
            // if `lm` is not reliable
            // remove `lm` from the buffer and the database
            lm_state = lm_state_t::Invalid;
        }
        else if (lm->first_keyfrm_id_ < cur_keyfrm_id
                 && num_reliable_keyfrms_ < (cur_keyfrm_id - lm->first_keyfrm_id_)) {
            // if the number of the observers of `lm` is sufficient after some keyframes were inserted
            // remove `lm` from the buffer
            lm_state = lm_state_t::Valid;
        }

        // select to remove `lm` according to the state
        if (lm_state == lm_state_t::Valid) {
            iter = fresh_landmarks_.erase(iter);
        }
        else if (lm_state == lm_state_t::Invalid) {
            ++num_removed;
            lm->prepare_for_erasing(map_db_);
            iter = fresh_landmarks_.erase(iter);
        }
        else {
            // hold decision because the state is NotClear
            iter++;
        }
    }

    return num_removed;
}

bool local_map_cleaner::has_close_covisible_neighbor(const std::shared_ptr<data::keyframe>& keyfrm) const {
    if (max_keyfrm_gap_dist_ <= 0.0) {
        return true;
    }
    const Vec3_t cur_pos = keyfrm->get_trans_wc();
    const double max_gap_sq = max_keyfrm_gap_dist_ * max_keyfrm_gap_dist_;
    const auto covisibilities = keyfrm->graph_node_->get_covisibilities();
    for (const auto& ngh : covisibilities) {
        if (!ngh || ngh->will_be_erased() || *ngh == *keyfrm) {
            continue;
        }
        if ((ngh->get_trans_wc() - cur_pos).squaredNorm() <= max_gap_sq) {
            return true;
        }
    }
    return false;
}

bool local_map_cleaner::erase_if_redundant(const std::shared_ptr<data::keyframe>& keyfrm,
                                           unsigned int cur_keyfrm_id,
                                           bool protect_recent_window,
                                           unsigned int fixed_kf_thr) const {
    constexpr unsigned int window_size_not_to_remove = 2;

    if (!keyfrm || keyfrm->will_be_erased()) {
        return false;
    }
    // cannot remove the root node, locked (e.g., loop-edge) keyframes, or marker-observing keyframes
    if (keyfrm->graph_node_->is_spanning_root()
        || keyfrm->cannot_be_erased()
        || keyfrm->has_markers()) {
        return false;
    }
    // Protect keyframes in the fixed base map: half-open range [0, fixed_kf_thr)
    // since set_fixed_keyframe_id_threshold() assigns next_keyframe_id_.
    if (fixed_kf_thr > 0 && keyfrm->id_ < fixed_kf_thr) {
        return false;
    }
    // cannot remove the recent keyframe(s) (overflow-safe)
    if (protect_recent_window
        && keyfrm->id_ <= cur_keyfrm_id
        && (cur_keyfrm_id - keyfrm->id_) <= window_size_not_to_remove) {
        return false;
    }
    // ensure at least one live covisible neighbor exists within max_keyfrm_gap_dist_ at erasure time
    if (!has_close_covisible_neighbor(keyfrm)) {
        return false;
    }

    unsigned int num_redundant_obs = 0;
    unsigned int num_valid_obs = 0;
    count_redundant_observations(keyfrm, num_valid_obs, num_redundant_obs);

    if (num_valid_obs == 0) {
        return false;
    }

    if (redundant_obs_ratio_thr_ <= static_cast<float>(num_redundant_obs) / num_valid_obs) {
        // prepare_for_erasing() updates descriptor and prediction parameters for surviving landmarks.
        keyfrm->prepare_for_erasing(map_db_, bow_db_);
        return keyfrm->will_be_erased();
    }
    return false;
}

unsigned int local_map_cleaner::remove_redundant_keyframes(const std::shared_ptr<data::keyframe>& cur_keyfrm) const {
    if (!cur_keyfrm || redundant_obs_ratio_thr_ < 0.0 || top_n_covisibilities_to_search_ <= 0) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);
    const unsigned int fixed_kf_thr = map_db_ ? map_db_->get_fixed_keyframe_id_threshold() : 0;
    unsigned int num_removed = 0;
    const auto cur_covisibilities = cur_keyfrm->graph_node_->get_top_n_covisibilities(top_n_covisibilities_to_search_);
    for (const auto& covisibility : cur_covisibilities) {
        if (erase_if_redundant(covisibility, cur_keyfrm->id_, true, fixed_kf_thr)) {
            ++num_removed;
        }
    }

    if (num_removed > 0) {
        util::diagnostic_counters::instance().cleaner_redundant_kfs_erased.fetch_add(num_removed, std::memory_order_relaxed);
    }

    return num_removed;
}

unsigned int local_map_cleaner::remove_redundant_keyframes_global(unsigned int cur_keyfrm_id,
                                                                  bool protect_recent_window,
                                                                  unsigned int max_to_remove) const {
    if (!map_db_ || redundant_obs_ratio_thr_ < 0.0) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(data::map_database::mtx_database_);
    const unsigned int fixed_kf_thr = map_db_->get_fixed_keyframe_id_threshold();
    auto all_keyfrms = map_db_->get_all_keyframes();
    std::sort(all_keyfrms.begin(), all_keyfrms.end(),
              [](const std::shared_ptr<data::keyframe>& a, const std::shared_ptr<data::keyframe>& b) {
                  if (!a || !b) {
                      return static_cast<bool>(a);
                  }
                  return a->id_ < b->id_;
              });

    unsigned int num_removed = 0;
    for (const auto& kf : all_keyfrms) {
        if (!kf || kf->will_be_erased()) {
            continue;
        }
        if (erase_if_redundant(kf, cur_keyfrm_id, protect_recent_window, fixed_kf_thr)) {
            ++num_removed;
            if (max_to_remove > 0 && num_removed >= max_to_remove) {
                break;
            }
        }
    }

    if (num_removed > 0) {
        util::diagnostic_counters::instance().cleaner_redundant_kfs_erased.fetch_add(num_removed, std::memory_order_relaxed);
    }

    return num_removed;
}

void local_map_cleaner::count_redundant_observations(const std::shared_ptr<data::keyframe>& keyfrm, unsigned int& num_valid_obs, unsigned int& num_redundant_obs) const {
    // if the number of keyframes that observes the landmark with more reliable scale than the specified keyframe does,
    // it is considered as redundant
    constexpr unsigned int num_better_obs_thr = 3;

    num_valid_obs = 0;
    num_redundant_obs = 0;
    if (!keyfrm) {
        return;
    }

    const bool use_dist_ratio = redundant_obs_dist_margin_ > 0.0
                                && keyfrm->orb_params_
                                && keyfrm->orb_params_->num_levels_ <= 1;
    const Vec3_t cur_cam_center = use_dist_ratio ? keyfrm->get_trans_wc() : Vec3_t::Zero();
    const double margin_sq = use_dist_ratio ? (redundant_obs_dist_margin_ * redundant_obs_dist_margin_) : 0.0;

    const auto landmarks = keyfrm->get_landmarks();
    for (unsigned int idx = 0; idx < landmarks.size(); ++idx) {
        const auto& lm = landmarks.at(idx);
        if (!lm) {
            continue;
        }
        if (lm->will_be_erased()) {
            continue;
        }

        // if depth is within the valid range, it won't be considered
        if (keyfrm->depth_is_available()) {
            assert(!keyfrm->frm_obs_.depths_.empty());
            const auto depth = keyfrm->frm_obs_.depths_.at(idx);
            if (depth < 0.0 || keyfrm->camera_->depth_thr_ < depth) {
                continue;
            }
        }

        ++num_valid_obs;

        // if the number of the obs is smaller than the threshold, cannot remote the observers
        if (lm->num_observations() <= num_better_obs_thr) {
            continue;
        }

        const Vec3_t lm_pos = use_dist_ratio ? lm->get_pos_in_world() : Vec3_t::Zero();
        const double max_ngh_dist_sq = use_dist_ratio ? (margin_sq * (lm_pos - cur_cam_center).squaredNorm()) : 0.0;
        // get observers of `lm`
        const auto observations = lm->get_observations();

        bool obs_by_keyfrm_is_redundant = false;

        // the number of the keyframes that observe `lm` with the more reliable (closer) scale
        unsigned int num_better_obs = 0;

        for (const auto& obs : observations) {
            const auto ngh_keyfrm = obs.first.lock();
            if (!ngh_keyfrm || ngh_keyfrm->will_be_erased() || *ngh_keyfrm == *keyfrm) {
                continue;
            }

            bool is_better = false;
            if (use_dist_ratio) {
                is_better = (lm_pos - ngh_keyfrm->get_trans_wc()).squaredNorm() <= max_ngh_dist_sq;
            }
            else {
                // `keyfrm` and `ngh_keyfrm` observe `lm` at these scale levels
                const auto scale_level = keyfrm->frm_obs_.undist_keypts_.at(idx).octave;
                const auto ngh_scale_level = ngh_keyfrm->frm_obs_.undist_keypts_.at(obs.second).octave;
                is_better = (ngh_scale_level <= scale_level + 1);
            }

            if (is_better) {
                // the observation by `ngh_keyfrm` is more reliable than `keyfrm`
                ++num_better_obs;
                if (num_better_obs_thr <= num_better_obs) {
                    // if the number of the better observations is greater than the threshold,
                    // consider the observation of `lm` by `keyfrm` is redundant
                    obs_by_keyfrm_is_redundant = true;
                    break;
                }
            }
        }

        if (obs_by_keyfrm_is_redundant) {
            ++num_redundant_obs;
        }
    }
}

} // namespace module
} // namespace stella_vslam
