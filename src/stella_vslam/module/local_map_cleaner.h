#ifndef STELLA_VSLAM_MODULE_LOCAL_MAP_CLEANER_H
#define STELLA_VSLAM_MODULE_LOCAL_MAP_CLEANER_H

#include <list>
#include <memory>

#include <yaml-cpp/yaml.h>

namespace stella_vslam {

namespace data {
class keyframe;
class landmark;
class bow_database;
class map_database;
} // namespace data

namespace module {

class local_map_cleaner {
public:
    /**
     * Constructor
     */
    explicit local_map_cleaner(const YAML::Node& yaml_node, data::map_database* map_db, data::bow_database* bow_db);

    /**
     * Destructor
     */
    ~local_map_cleaner() = default;

    /**
     * Add fresh landmark to check their redundancy
     */
    void add_fresh_landmark(const std::shared_ptr<data::landmark>& lm) {
        if (lm) {
            fresh_landmarks_.push_back(lm);
        }
    }

    /**
     * Reset the buffer
     */
    void reset();

    /**
     * Remove redundant landmarks
     */
    unsigned int remove_invalid_landmarks(const unsigned int cur_keyfrm_id);

    /**
     * Remove redundant keyframes
     */
    unsigned int remove_redundant_keyframes(const std::shared_ptr<data::keyframe>& cur_keyfrm) const;

    /**
     * Scan all keyframes in ascending ID order and remove redundant ones
     * (including past keyframes outside top_n_covisibilities_to_search_).
     *
     * NOTE: Holds map_database::mtx_database_ for the full scan and any landmark
     * descriptor/normal recomputations during keyframe erasure; intended for offline
     * or paused-mapper passes (e.g., refine_map) rather than tight online loops.
     *
     * @param cur_keyfrm_id Current keyframe ID (used when protect_recent_window is true)
     * @param protect_recent_window If true, protect keyframes within recent window of cur_keyfrm_id
     * @param max_to_remove Maximum number of keyframes to remove (0 means unlimited)
     */
    unsigned int remove_redundant_keyframes_global(unsigned int cur_keyfrm_id = 0,
                                                   bool protect_recent_window = false,
                                                   unsigned int max_to_remove = 0) const;

    /**
     * Count the valid and the redundant observations in the specified keyframe
     */
    void count_redundant_observations(const std::shared_ptr<data::keyframe>& keyfrm, unsigned int& num_valid_obs, unsigned int& num_redundant_obs) const;

private:
    //! Return true if max_keyfrm_gap_dist_ is disabled or a live covisible neighbor exists within range
    bool has_close_covisible_neighbor(const std::shared_ptr<data::keyframe>& keyfrm) const;

    //! Erase keyfrm if unprotected, within gap guard, and exceeding redundant observation ratio threshold
    bool erase_if_redundant(const std::shared_ptr<data::keyframe>& keyfrm,
                            unsigned int cur_keyfrm_id,
                            bool protect_recent_window,
                            unsigned int fixed_kf_thr) const;

    //! map database
    data::map_database* map_db_ = nullptr;
    //! BoW database
    data::bow_database* bow_db_ = nullptr;

    //!
    double redundant_obs_ratio_thr_;

    //!
    double observed_ratio_thr_ = 0.3;

    //!
    unsigned int num_reliable_keyfrms_ = 2;

    //! Top n covisibilities to search (0 means disabled)
    unsigned int top_n_covisibilities_to_search_;

    //! Distance-ratio margin for single-scale descriptors (0.0 means disabled, use legacy octave check)
    double redundant_obs_dist_margin_ = 0.0;

    //! Maximum allowed distance [m] to at least one surviving covisible neighbor at erasure time (0.0 means disabled)
    double max_keyfrm_gap_dist_ = 0.0;

    //! fresh landmarks to check their redundancy
    std::list<std::shared_ptr<data::landmark>> fresh_landmarks_;
};

} // namespace module
} // namespace stella_vslam

#endif // STELLA_VSLAM_MODULE_LOCAL_MAP_CLEANER_H
