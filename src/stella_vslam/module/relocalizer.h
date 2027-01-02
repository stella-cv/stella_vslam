#ifndef STELLA_VSLAM_MODULE_RELOCALIZER_H
#define STELLA_VSLAM_MODULE_RELOCALIZER_H

#include "stella_vslam/match/bow_tree.h"
#include "stella_vslam/match/projection.h"
#include "stella_vslam/match/robust.h"
#include "stella_vslam/optimize/pose_optimizer.h"
#include "stella_vslam/solve/pnp_solver.h"

#include <memory>

namespace stella_vslam {

namespace data {
class frame;
class bow_database;
} // namespace data

namespace module {

class relocalizer {
public:
    //! Constructor
    explicit relocalizer(const std::shared_ptr<optimize::pose_optimizer>& pose_optimizer,
                         const double bow_match_lowe_ratio = 0.75, const double proj_match_lowe_ratio = 0.9,
                         const double robust_match_lowe_ratio = 0.8,
                         const unsigned int min_num_bow_matches = 20, const unsigned int min_num_valid_obs = 50,
                         const bool use_fixed_seed = false,
                         const bool search_neighbor = true,
                         const unsigned int top_n_covisibilities_to_search = 10,
                         const float num_common_words_thr_ratio = 0.8f,
                         const unsigned int max_num_ransac_iter = 30,
                         const unsigned int max_num_local_keyfrms = 60,
                         const match::scale_distance_filter& scale_dist_filter = match::scale_distance_filter(),
                         const match::distance_thresholds& desc_dist_thrs = match::distance_thresholds(),
                         const bool use_idf_query = false,
                         const float max_word_df_ratio = 0.15f,
                         const unsigned int max_num_candidates = 10);

    explicit relocalizer(const std::shared_ptr<optimize::pose_optimizer>& pose_optimizer, const YAML::Node& yaml_node,
                         const match::scale_distance_filter& scale_dist_filter = match::scale_distance_filter(),
                         const match::distance_thresholds& desc_dist_thrs = match::distance_thresholds());

    //! Destructor
    virtual ~relocalizer();

    //! Relocalize the specified frame
    bool relocalize(data::bow_database* bow_db, data::frame& curr_frm);

    //! Relocalize the specified frame by given candidates list
    bool reloc_by_candidates(data::frame& curr_frm,
                             const std::vector<std::shared_ptr<stella_vslam::data::keyframe>>& reloc_candidates,
                             bool use_robust_matcher = false);
    bool reloc_by_candidate(data::frame& curr_frm,
                            const std::shared_ptr<stella_vslam::data::keyframe>& candidate_keyfrm,
                            bool use_robust_matcher);
    bool relocalize_by_pnp_solver(data::frame& curr_frm,
                                  const std::shared_ptr<stella_vslam::data::keyframe>& candidate_keyfrm,
                                  bool use_robust_matcher,
                                  std::vector<unsigned int>& inlier_indices,
                                  std::vector<std::shared_ptr<data::landmark>>& matched_landmarks) const;
    bool optimize_pose(data::frame& curr_frm,
                       const std::shared_ptr<stella_vslam::data::keyframe>& candidate_keyfrm,
                       std::vector<bool>& outlier_flags) const;
    bool refine_pose(data::frame& curr_frm,
                     const std::shared_ptr<stella_vslam::data::keyframe>& candidate_keyfrm,
                     const std::set<std::shared_ptr<data::landmark>>& already_found_landmarks) const;
    bool refine_pose_by_local_map(data::frame& curr_frm,
                                  const std::shared_ptr<stella_vslam::data::keyframe>& candidate_keyfrm) const;

private:
    //! Extract valid (non-deleted) landmarks from landmark vector
    std::vector<unsigned int> extract_valid_indices(const std::vector<std::shared_ptr<data::landmark>>& landmarks) const;

    //! Setup PnP solver with the specified 2D-3D matches
    std::unique_ptr<solve::pnp_solver> setup_pnp_solver(const std::vector<unsigned int>& valid_indices,
                                                        const eigen_alloc_vector<Vec3_t>& bearings,
                                                        const std::vector<cv::KeyPoint>& keypts,
                                                        const std::vector<std::shared_ptr<data::landmark>>& matched_landmarks,
                                                        const std::vector<float>& scale_factors) const;

    //! minimum threshold of the number of BoW matches
    const unsigned int min_num_bow_matches_;
    //! minimum threshold of the number of valid (= inlier after pose optimization) matches
    const unsigned int min_num_valid_obs_;

    //! BoW matcher
    const match::bow_tree bow_matcher_;
    //! projection matcher
    const match::projection proj_matcher_;
    //! robust matcher
    const match::robust robust_matcher_;
    //! pose optimizer
    std::shared_ptr<optimize::pose_optimizer> pose_optimizer_ = nullptr;

    //! Use fixed random seed for RANSAC if true
    const bool use_fixed_seed_ = false;

    //! If true, points used by the PnP solver are searched not only from candidate keyframes, but also from neighbor keyframes
    const bool search_neighbor_ = true;
    //! number of neighbor keyframes
    const unsigned int top_n_covisibilities_to_search_ = 10;

    const float num_common_words_thr_ratio_ = 0.8f;

    const unsigned int max_num_ransac_iter_ = 30;

    const unsigned int max_num_local_keyfrms_ = 60;

    const match::scale_distance_filter scale_dist_filter_;

    const match::distance_thresholds desc_dist_thrs_;

    //! If true, use online TF-IDF stop-word-pruned top-K query instead of raw BoW score threshold
    const bool use_idf_query_ = false;
    //! Maximum document frequency ratio for stop-word pruning in TF-IDF query
    const float max_word_df_ratio_ = 0.15f;
    //! Maximum number of top-K candidates retrieved by TF-IDF query
    const unsigned int max_num_candidates_ = 10;
};

} // namespace module
} // namespace stella_vslam

#endif // STELLA_VSLAM_MODULE_RELOCALIZER_H
