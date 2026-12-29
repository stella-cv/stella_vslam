#include "stella_vslam/util/diagnostic_counters.h"

#include <algorithm>
#include <numeric>

#include <spdlog/spdlog.h>

namespace stella_vslam {
namespace util {

diagnostic_counters& diagnostic_counters::instance() {
    static diagnostic_counters inst;
    return inst;
}

void diagnostic_counters::reset() {
    can_observe_total_checked.store(0, std::memory_order_relaxed);
    can_observe_rej_out_of_image.store(0, std::memory_order_relaxed);
    can_observe_rej_too_near.store(0, std::memory_order_relaxed);
    can_observe_rej_too_far.store(0, std::memory_order_relaxed);
    can_observe_rej_viewing_angle.store(0, std::memory_order_relaxed);
    can_observe_passed.store(0, std::memory_order_relaxed);

    proj_rej_empty_cell.store(0, std::memory_order_relaxed);
    proj_rej_stereo_err.store(0, std::memory_order_relaxed);
    proj_rej_desc_thr_high.store(0, std::memory_order_relaxed);
    proj_rej_lowe_ratio.store(0, std::memory_order_relaxed);
    proj_matched.store(0, std::memory_order_relaxed);

    tri_rej_low_parallax.store(0, std::memory_order_relaxed);
    tri_rej_neg_depth.store(0, std::memory_order_relaxed);
    tri_rej_reproj_err.store(0, std::memory_order_relaxed);
    tri_rej_scale_ratio.store(0, std::memory_order_relaxed);
    tri_succeeded.store(0, std::memory_order_relaxed);
    tri_rej_scale_ratio_max_dist_ratio.store(0.0, std::memory_order_relaxed);

    fuse_rej_out_of_image.store(0, std::memory_order_relaxed);
    fuse_rej_dist_near.store(0, std::memory_order_relaxed);
    fuse_rej_dist_far.store(0, std::memory_order_relaxed);
    fuse_rej_viewing_angle.store(0, std::memory_order_relaxed);
    fuse_rej_empty_cell.store(0, std::memory_order_relaxed);
    fuse_rej_reproj_chi2.store(0, std::memory_order_relaxed);
    fuse_rej_desc_thr_low.store(0, std::memory_order_relaxed);
    fuse_fused_or_connected.store(0, std::memory_order_relaxed);

    robust_tri_rej_desc_thr_low.store(0, std::memory_order_relaxed);
    robust_tri_rej_epipole.store(0, std::memory_order_relaxed);
    robust_tri_rej_epipolar_angle.store(0, std::memory_order_relaxed);
    robust_tri_rej_lowe_ratio.store(0, std::memory_order_relaxed);
    robust_tri_matched.store(0, std::memory_order_relaxed);

    bow_tri_rej_desc_thr_low.store(0, std::memory_order_relaxed);
    bow_tri_rej_epipole.store(0, std::memory_order_relaxed);
    bow_tri_rej_epipolar_angle.store(0, std::memory_order_relaxed);
    bow_tri_rej_lowe_ratio.store(0, std::memory_order_relaxed);
    bow_tri_matched.store(0, std::memory_order_relaxed);

    pose_opt_calls.store(0, std::memory_order_relaxed);
    pose_opt_init_obs.store(0, std::memory_order_relaxed);
    pose_opt_bad_obs.store(0, std::memory_order_relaxed);
    cleaner_redundant_kfs_erased.store(0, std::memory_order_relaxed);

    track_total_frames.store(0, std::memory_order_relaxed);
    track_lost_count.store(0, std::memory_order_relaxed);
    track_succeeded_frames.store(0, std::memory_order_relaxed);
    track_sum_tracked_lms.store(0, std::memory_order_relaxed);

    liftfeat_calls.store(0, std::memory_order_relaxed);
    liftfeat_total_kpts.store(0, std::memory_order_relaxed);

    std::lock_guard<std::mutex> lock(mtx_stats_);
    track_times_ms_.clear();
    liftfeat_resp_min_ = 1e9;
    liftfeat_resp_max_ = -1e9;
    liftfeat_resp_sum_ = 0.0;
    liftfeat_resp_count_ = 0;
}

void diagnostic_counters::record_tri_rej_dist_ratio(double ratio_val) {
    double cur = tri_rej_scale_ratio_max_dist_ratio.load(std::memory_order_relaxed);
    while (cur < ratio_val && !tri_rej_scale_ratio_max_dist_ratio.compare_exchange_weak(cur, ratio_val, std::memory_order_relaxed)) {
    }
}

void diagnostic_counters::record_track_time_ms(double elapsed_ms) {
    std::lock_guard<std::mutex> lock(mtx_stats_);
    track_times_ms_.push_back(elapsed_ms);
}

void diagnostic_counters::record_liftfeat_responses(float min_resp, float max_resp, double sum_resp, uint64_t count) {
    liftfeat_calls.fetch_add(1, std::memory_order_relaxed);
    liftfeat_total_kpts.fetch_add(count, std::memory_order_relaxed);
    if (count == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(mtx_stats_);
    if (static_cast<double>(min_resp) < liftfeat_resp_min_) {
        liftfeat_resp_min_ = static_cast<double>(min_resp);
    }
    if (static_cast<double>(max_resp) > liftfeat_resp_max_) {
        liftfeat_resp_max_ = static_cast<double>(max_resp);
    }
    liftfeat_resp_sum_ += sum_resp;
    liftfeat_resp_count_ += count;
}

void diagnostic_counters::log_summary(size_t map_num_keyframes, size_t map_num_landmarks, double mean_track_length) const {
    const auto co_total = can_observe_total_checked.load(std::memory_order_relaxed);
    const auto co_oob = can_observe_rej_out_of_image.load(std::memory_order_relaxed);
    const auto co_near = can_observe_rej_too_near.load(std::memory_order_relaxed);
    const auto co_far = can_observe_rej_too_far.load(std::memory_order_relaxed);
    const auto co_ang = can_observe_rej_viewing_angle.load(std::memory_order_relaxed);
    const auto co_pass = can_observe_passed.load(std::memory_order_relaxed);
    spdlog::info("[DIAG][can_observe] total_checked={} rej_out_of_image={} rej_too_near={} rej_too_far={} rej_viewing_angle={} passed={}",
                 co_total, co_oob, co_near, co_far, co_ang, co_pass);

    const auto pr_empty = proj_rej_empty_cell.load(std::memory_order_relaxed);
    const auto pr_stereo = proj_rej_stereo_err.load(std::memory_order_relaxed);
    const auto pr_desc = proj_rej_desc_thr_high.load(std::memory_order_relaxed);
    const auto pr_lowe = proj_rej_lowe_ratio.load(std::memory_order_relaxed);
    const auto pr_match = proj_matched.load(std::memory_order_relaxed);
    spdlog::info("[DIAG][proj_match] rej_empty_cell={} rej_stereo_err={} rej_desc_thr_high={} rej_lowe_ratio={} matched={}",
                 pr_empty, pr_stereo, pr_desc, pr_lowe, pr_match);

    const auto tr_par = tri_rej_low_parallax.load(std::memory_order_relaxed);
    const auto tr_neg = tri_rej_neg_depth.load(std::memory_order_relaxed);
    const auto tr_rep = tri_rej_reproj_err.load(std::memory_order_relaxed);
    const auto tr_scl = tri_rej_scale_ratio.load(std::memory_order_relaxed);
    const auto tr_ok = tri_succeeded.load(std::memory_order_relaxed);
    const auto tr_max_r = tri_rej_scale_ratio_max_dist_ratio.load(std::memory_order_relaxed);
    spdlog::info("[DIAG][triangulate] rej_low_parallax={} rej_neg_depth={} rej_reproj_err={} rej_scale_ratio={} (max_dist_ratio={:.3f}) succeeded={}",
                 tr_par, tr_neg, tr_rep, tr_scl, tr_max_r, tr_ok);

    const auto fu_oob = fuse_rej_out_of_image.load(std::memory_order_relaxed);
    const auto fu_near = fuse_rej_dist_near.load(std::memory_order_relaxed);
    const auto fu_far = fuse_rej_dist_far.load(std::memory_order_relaxed);
    const auto fu_ang = fuse_rej_viewing_angle.load(std::memory_order_relaxed);
    const auto fu_emp = fuse_rej_empty_cell.load(std::memory_order_relaxed);
    const auto fu_chi = fuse_rej_reproj_chi2.load(std::memory_order_relaxed);
    const auto fu_desc = fuse_rej_desc_thr_low.load(std::memory_order_relaxed);
    const auto fu_ok = fuse_fused_or_connected.load(std::memory_order_relaxed);
    spdlog::info("[DIAG][fuse] rej_out_of_image={} rej_dist_near={} rej_dist_far={} rej_viewing_angle={} rej_empty_cell={} rej_reproj_chi2={} rej_desc_thr_low={} fused_or_connected={}",
                 fu_oob, fu_near, fu_far, fu_ang, fu_emp, fu_chi, fu_desc, fu_ok);

    const auto rb_desc = robust_tri_rej_desc_thr_low.load(std::memory_order_relaxed);
    const auto rb_epi = robust_tri_rej_epipole.load(std::memory_order_relaxed);
    const auto rb_ang = robust_tri_rej_epipolar_angle.load(std::memory_order_relaxed);
    const auto rb_lowe = robust_tri_rej_lowe_ratio.load(std::memory_order_relaxed);
    const auto rb_ok = robust_tri_matched.load(std::memory_order_relaxed);
    spdlog::info("[DIAG][tri_match_robust] rej_desc_thr_low={} rej_epipole={} rej_epipolar_angle={} rej_lowe_ratio={} matched={}",
                 rb_desc, rb_epi, rb_ang, rb_lowe, rb_ok);

    const auto bw_desc = bow_tri_rej_desc_thr_low.load(std::memory_order_relaxed);
    const auto bw_epi = bow_tri_rej_epipole.load(std::memory_order_relaxed);
    const auto bw_ang = bow_tri_rej_epipolar_angle.load(std::memory_order_relaxed);
    const auto bw_lowe = bow_tri_rej_lowe_ratio.load(std::memory_order_relaxed);
    const auto bw_ok = bow_tri_matched.load(std::memory_order_relaxed);
    spdlog::info("[DIAG][tri_match_bow] rej_desc_thr_low={} rej_epipole={} rej_epipolar_angle={} rej_lowe_ratio={} matched={}",
                 bw_desc, bw_epi, bw_ang, bw_lowe, bw_ok);

    const auto po_calls = pose_opt_calls.load(std::memory_order_relaxed);
    const auto po_init = pose_opt_init_obs.load(std::memory_order_relaxed);
    const auto po_bad = pose_opt_bad_obs.load(std::memory_order_relaxed);
    const double outlier_pct = (po_init > 0) ? (100.0 * static_cast<double>(po_bad) / static_cast<double>(po_init)) : 0.0;
    const auto kf_erased = cleaner_redundant_kfs_erased.load(std::memory_order_relaxed);
    spdlog::info("[DIAG][pose_opt_cleaner] pose_opt_calls={} num_init_obs={} num_bad_obs={} (outlier_ratio={:.2f}%) num_redundant_kfs_erased={}",
                 po_calls, po_init, po_bad, outlier_pct, kf_erased);

    // Tracking stats & LiftFeat response stats
    const auto tot_frms = track_total_frames.load(std::memory_order_relaxed);
    const auto lost_cnt = track_lost_count.load(std::memory_order_relaxed);
    const auto ok_frms = track_succeeded_frames.load(std::memory_order_relaxed);
    const auto sum_lms = track_sum_tracked_lms.load(std::memory_order_relaxed);
    const double avg_tracked_lms = (ok_frms > 0) ? (static_cast<double>(sum_lms) / static_cast<double>(ok_frms)) : 0.0;

    double median_ms = 0.0;
    double mean_ms = 0.0;
    double lf_min = 0.0, lf_mean = 0.0, lf_max = 0.0;
    uint64_t lf_cnt = 0;
    const auto lf_calls = liftfeat_calls.load(std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(mtx_stats_);
        if (!track_times_ms_.empty()) {
            std::vector<double> sorted = track_times_ms_;
            std::sort(sorted.begin(), sorted.end());
            median_ms = sorted[sorted.size() / 2];
            mean_ms = std::accumulate(sorted.begin(), sorted.end(), 0.0) / static_cast<double>(sorted.size());
        }
        lf_cnt = liftfeat_resp_count_;
        if (lf_cnt > 0) {
            lf_min = liftfeat_resp_min_;
            lf_max = liftfeat_resp_max_;
            lf_mean = liftfeat_resp_sum_ / static_cast<double>(lf_cnt);
        }
    }

    spdlog::info("[DIAG][tracking_summary] total_frames={} lost_count={} avg_tracked_lms={:.2f} map_kfs={} map_lms={} mean_track_length={:.2f} track_time_median={:.2f}ms track_time_mean={:.2f}ms",
                 tot_frms, lost_cnt, avg_tracked_lms, map_num_keyframes, map_num_landmarks, mean_track_length, median_ms, mean_ms);

    if (lf_calls > 0) {
        spdlog::info("[DIAG][liftfeat_resp] calls={} total_kpts={} resp_min={:.4f} resp_mean={:.4f} resp_max={:.4f}",
                     lf_calls, lf_cnt, lf_min, lf_mean, lf_max);
    }
}

} // namespace util
} // namespace stella_vslam
