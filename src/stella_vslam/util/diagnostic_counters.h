#ifndef STELLA_VSLAM_UTIL_DIAGNOSTIC_COUNTERS_H
#define STELLA_VSLAM_UTIL_DIAGNOSTIC_COUNTERS_H

#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>

namespace stella_vslam {
namespace util {

struct diagnostic_counters {
    static diagnostic_counters& instance();

    void reset();

    // 1. data/frame.cc (can_observe)
    std::atomic<uint64_t> can_observe_total_checked{0};
    std::atomic<uint64_t> can_observe_rej_out_of_image{0};
    std::atomic<uint64_t> can_observe_rej_too_near{0};
    std::atomic<uint64_t> can_observe_rej_too_far{0};
    std::atomic<uint64_t> can_observe_rej_viewing_angle{0};
    std::atomic<uint64_t> can_observe_passed{0};

    // 2. match/projection.cc (match_frame_and_landmarks)
    std::atomic<uint64_t> proj_rej_empty_cell{0};
    std::atomic<uint64_t> proj_rej_stereo_err{0};
    std::atomic<uint64_t> proj_rej_desc_thr_high{0};
    std::atomic<uint64_t> proj_rej_lowe_ratio{0};
    std::atomic<uint64_t> proj_matched{0};

    // 3. module/two_view_triangulator.cc (triangulate)
    std::atomic<uint64_t> tri_rej_low_parallax{0};
    std::atomic<uint64_t> tri_rej_neg_depth{0};
    std::atomic<uint64_t> tri_rej_reproj_err{0};
    std::atomic<uint64_t> tri_rej_scale_ratio{0};
    std::atomic<uint64_t> tri_succeeded{0};
    std::atomic<double> tri_rej_scale_ratio_max_dist_ratio{0.0};

    // 4. match/fuse.cc (detect_duplication)
    std::atomic<uint64_t> fuse_rej_out_of_image{0};
    std::atomic<uint64_t> fuse_rej_dist_near{0};
    std::atomic<uint64_t> fuse_rej_dist_far{0};
    std::atomic<uint64_t> fuse_rej_viewing_angle{0};
    std::atomic<uint64_t> fuse_rej_empty_cell{0};
    std::atomic<uint64_t> fuse_rej_reproj_chi2{0};
    std::atomic<uint64_t> fuse_rej_desc_thr_low{0};
    std::atomic<uint64_t> fuse_fused_or_connected{0};

    // 5a. match/robust.cc (match_for_triangulation)
    std::atomic<uint64_t> robust_tri_rej_desc_thr_low{0};
    std::atomic<uint64_t> robust_tri_rej_epipole{0};
    std::atomic<uint64_t> robust_tri_rej_epipolar_angle{0};
    std::atomic<uint64_t> robust_tri_rej_lowe_ratio{0};
    std::atomic<uint64_t> robust_tri_matched{0};

    // 5b. match/bow_tree.cc (match_for_triangulation)
    std::atomic<uint64_t> bow_tri_rej_desc_thr_low{0};
    std::atomic<uint64_t> bow_tri_rej_epipole{0};
    std::atomic<uint64_t> bow_tri_rej_epipolar_angle{0};
    std::atomic<uint64_t> bow_tri_rej_lowe_ratio{0};
    std::atomic<uint64_t> bow_tri_matched{0};

    // 6. optimize/pose_optimizer_g2o.cc & module/local_map_cleaner.cc
    std::atomic<uint64_t> pose_opt_calls{0};
    std::atomic<uint64_t> pose_opt_init_obs{0};
    std::atomic<uint64_t> pose_opt_bad_obs{0};
    std::atomic<uint64_t> cleaner_redundant_kfs_erased{0};

    // Tracking summary stats
    std::atomic<uint64_t> track_total_frames{0};
    std::atomic<uint64_t> track_lost_count{0};
    std::atomic<uint64_t> track_succeeded_frames{0};
    std::atomic<uint64_t> track_sum_tracked_lms{0};

    // LiftFeat response stats (low-cost)
    std::atomic<uint64_t> liftfeat_calls{0};
    std::atomic<uint64_t> liftfeat_total_kpts{0};

    void record_tri_rej_dist_ratio(double ratio_val);
    void record_track_time_ms(double elapsed_ms);
    void record_liftfeat_responses(float min_resp, float max_resp, double sum_resp, uint64_t count);

    void log_summary(size_t map_num_keyframes, size_t map_num_landmarks, double mean_track_length) const;

private:
    diagnostic_counters() = default;

    mutable std::mutex mtx_stats_;
    std::vector<double> track_times_ms_;
    double liftfeat_resp_min_ = 1e9;
    double liftfeat_resp_max_ = -1e9;
    double liftfeat_resp_sum_ = 0.0;
    uint64_t liftfeat_resp_count_ = 0;
};

} // namespace util
} // namespace stella_vslam

#endif // STELLA_VSLAM_UTIL_DIAGNOSTIC_COUNTERS_H
