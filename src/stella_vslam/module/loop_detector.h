#ifndef STELLA_VSLAM_MODULE_LOOP_DETECTOR_H
#define STELLA_VSLAM_MODULE_LOOP_DETECTOR_H

#include "stella_vslam/data/bow_vocabulary.h"
#include "stella_vslam/match/base.h"
#include "stella_vslam/match/scale_distance_filter.h"
#include "stella_vslam/module/type.h"
#include "stella_vslam/optimize/transform_optimizer.h"
#include "stella_vslam/optimize/pose_optimizer.h"

#include <atomic>
#include <deque>
#include <memory>
#include <vector>

#include <Eigen/StdVector>
#include <yaml-cpp/yaml.h>

namespace stella_vslam {

namespace data {
class keyframe;
class bow_database;
} // namespace data

namespace module {

class loop_detector {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * Constructor
     */
    loop_detector(data::bow_database* bow_db, data::bow_vocabulary* bow_vocab, const YAML::Node& yaml_node, const bool fix_scale_in_Sim3_estimation,
                  const match::scale_distance_filter& scale_dist_filter = match::scale_distance_filter(),
                  const match::distance_thresholds& desc_dist_thrs = match::distance_thresholds());

    /**
     * Enable loop detection
     */
    void enable_loop_detector();

    /**
     * Disable loop detection
     */
    void disable_loop_detector();

    /**
     * Get the loop detector status
     */
    bool is_enabled() const;

    /**
     * Set the current keyframe
     */
    void set_current_keyframe(const std::shared_ptr<data::keyframe>& keyfrm);

    /**
     * Detect loop candidates using BoW vocabulary
     */
    bool detect_loop_candidates();

    /**
     * Add loop candidate
     */
    void add_loop_candidate(const std::shared_ptr<data::keyframe>& keyfrm);

    /**
     * Validate loop candidates selected in detect_loop_candidate()
     */
    bool validate_candidates();

    /**
     * Get the selected candidate keyframe after loop detection and validation
     */
    std::shared_ptr<data::keyframe> get_selected_candidate_keyframe() const;

    /**
     * Get the estimated Sim3 from the world the the current
     */
    g2o::Sim3 get_Sim3_world_to_current() const;

    /**
     * Get the matches between the keypoint indices of the current keyframe and the landmarks observed in the candidate
     */
    std::vector<std::shared_ptr<data::landmark>> current_matched_landmarks_observed_in_candidate() const;

    /**
     * Get the matches between the keypoint indices of the current keyframe and the landmarks observed in covisibilities of the candidate
     */
    std::vector<std::shared_ptr<data::landmark>> current_matched_landmarks_observed_in_candidate_covisibilities() const;

    /**
     * Set the keyframe ID when loop correction is performed
     */
    void set_loop_correct_keyframe_id(const unsigned int loop_correct_keyfrm_id);

    /**
     * Reset internal detection buffers, cooldown state, and cached references
     */
    void reset();

private:
    struct sim3_detection_record {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        unsigned int seq_idx_ = 0;
        g2o::Sim3 delta_sim3_;
    };

    /**
     * Insert a candidate into loop_candidates_to_validate_ while preserving order and uniqueness
     */
    void insert_unique_candidate(const std::shared_ptr<data::keyframe>& keyfrm);

    /**
     * called by detect_loop_candidates
     */
    bool detect_loop_candidates_impl();

    /**
     * called by validate_candidates
     */
    bool validate_candidates_impl();

    /**
     * Compute the minimum score among covisibilities
     */
    float compute_min_score_in_covisibilities(const std::shared_ptr<data::keyframe>& keyfrm) const;

    /**
     * Find continuously detected keyframe sets
     */
    keyframe_sets find_continuously_detected_keyframe_sets(const keyframe_sets& prev_cont_detected_keyfrm_sets,
                                                           const std::vector<std::shared_ptr<data::keyframe>>& keyfrms_to_search) const;

    /**
     * Select ONE candidate from the candidates via linear and nonlinear Sim3 validation
     */
    bool select_loop_candidate_via_Sim3(
        const std::vector<std::shared_ptr<data::keyframe>>& loop_candidates,
        std::shared_ptr<data::keyframe>& selected_candidate,
        g2o::Sim3& g2o_Sim3_world_to_curr,
        std::vector<std::shared_ptr<data::landmark>>& curr_match_lms_observed_in_cand) const;

    //! BoW database
    data::bow_database* bow_db_;
    //! BoW vocabulary
    data::bow_vocabulary* bow_vocab_;

    //! transform optimizer
    const optimize::transform_optimizer transform_optimizer_;

    //! pose optimizer
    std::unique_ptr<optimize::pose_optimizer> pose_optimizer_ = nullptr;

    //! flag which indicates the loop detector is enabled or not
    std::atomic<bool> loop_detector_is_enabled_{true};

    //! for stereo/RGBD models, fix scale when estimating Sim3
    const bool fix_scale_in_Sim3_estimation_;

    //! the threshold of the number of mutual matches after the Sim3 estimation
    const unsigned int num_final_matches_thr_;

    //! the threshold of the continuity of continuously detected keyframe set
    const unsigned int min_continuity_;

    //-----------------------------------------
    // Parameters

    //! If true, reject by distance on essential graph
    int reject_by_graph_distance_ = false;

    //! Minimum distance to allow for loop candidates
    int min_distance_on_graph_ = 50;

    //! Minimum number of matches to allow for loop candidates
    unsigned int num_matches_thr_ = 20;

    //! Minimum number of matches to allow for loop candidates after brute force matching. (0 means disabled)
    unsigned int num_matches_thr_brute_force_ = 0;

    //! Minimum number of matches to allow for loop candidates after optimization by transform_optimizer
    unsigned int num_optimized_inliers_thr_ = 20;

    //! Top n covisibilities to search (0 means disabled)
    unsigned int top_n_covisibilities_to_search_;

    //! If true, use online TF-IDF stop-word-pruned top-K query instead of raw BoW score threshold
    bool use_idf_query_ = false;
    //! Maximum document frequency ratio for stop-word pruning in TF-IDF query
    float max_word_df_ratio_ = 0.15f;
    //! Maximum number of top-K candidates retrieved by TF-IDF query
    unsigned int max_num_candidates_ = 5;

    //! Valid Sim3 scale bounds (0.0 means disabled)
    double min_scale_ratio_ = 0.0;
    double max_scale_ratio_ = 0.0;

    //! Minimum keyframe ID interval after a loop correction before detecting another loop
    unsigned int min_loop_interval_kfs_ = 10;

    //! Multi-KF temporal Sim3 consistency verification (1 means disabled)
    unsigned int min_consistent_sim3_kfs_ = 1;
    unsigned int sim3_consistency_window_kfs_ = 12;
    double sim3_consistency_max_pos_diff_ = 1.5;
    double sim3_consistency_max_rot_deg_ = 8.0;
    double sim3_consistency_max_scale_diff_ = 0.15;

    //-----------------------------------------
    // variables for loop detection and correction

    //! current keyframe
    std::shared_ptr<data::keyframe> cur_keyfrm_;
    //! final loop candidate
    std::shared_ptr<data::keyframe> selected_candidate_ = nullptr;

    //! previously detected keyframe sets as loop candidate
    keyframe_sets cont_detected_keyfrm_sets_;
    //! loop candidates for validation (ordered by descending score)
    std::vector<std::shared_ptr<data::keyframe>> loop_candidates_to_validate_;

    //! recent Sim3 detections for multi-KF temporal consistency verification
    std::deque<sim3_detection_record, Eigen::aligned_allocator<sim3_detection_record>> recent_sim3_detections_;
    //! monotonic query sequence counter (immune to culled keyframe ID gaps)
    unsigned int cur_keyfrm_seq_idx_ = 0;
    //! skip temporal consistency check for manually added candidates
    bool skip_temporal_consistency_ = false;

    //! matches between the keypoint indices of the current keyframe and the landmarks observed in the candidate
    std::vector<std::shared_ptr<data::landmark>> curr_match_lms_observed_in_cand_;
    //! matches between the keypoint indices of the current keyframe and the landmarks observed in covisibilities of the candidate
    std::vector<std::shared_ptr<data::landmark>> curr_match_lms_observed_in_cand_covis_;

    //! the Sim3 camera pose of the current keyframe AFTER loop correction (in Mat44_t format)
    Mat44_t Sim3_world_to_curr_;
    //! the Sim3 camera pose of the current keyframe AFTER loop correction (in g2o::Sim3 format)
    g2o::Sim3 g2o_Sim3_world_to_curr_;

    //! the keyframe ID when the previous loop correction was performed
    unsigned int prev_loop_correct_keyfrm_id_ = 0;
    bool has_prev_loop_correction_ = false;

    //! Use fixed random seed for RANSAC if true
    const bool use_fixed_seed_;

    const float num_common_words_thr_ratio_ = 0.8f;

    const match::scale_distance_filter scale_dist_filter_;

    const match::distance_thresholds desc_dist_thrs_;
};

} // namespace module
} // namespace stella_vslam

#endif // STELLA_VSLAM_MODULE_LOOP_DETECTOR_H
