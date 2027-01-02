#include "stella_vslam/camera/equirectangular.h"
#include "stella_vslam/data/bow_database.h"
#include "stella_vslam/data/bow_vocabulary.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/data/map_database.h"
#include "stella_vslam/data/marker.h"
#include "stella_vslam/feature/orb_params.h"
#include "stella_vslam/module/local_map_cleaner.h"

#include <gtest/gtest.h>

#include <limits>
#include <yaml-cpp/yaml.h>

using namespace stella_vslam;

namespace {

std::shared_ptr<data::keyframe> make_dummy_keyframe(
    unsigned int id,
    unsigned int num_kps,
    camera::base* camera,
    const feature::orb_params* orb_params) {
    cv::Mat descs = cv::Mat::zeros(static_cast<int>(num_kps), 32, CV_8U);
    std::vector<cv::KeyPoint> kps;
    kps.reserve(num_kps);
    eigen_alloc_vector<Vec3_t> bearings;
    bearings.reserve(num_kps);
    std::vector<float> stereo_x_right(num_kps, -1.0f);
    std::vector<float> depths(num_kps, -1.0f);
    data::bow_feature_vector bow_feat_vec;
    for (unsigned int i = 0; i < num_kps; ++i) {
        kps.emplace_back(cv::Point2f(960.0f + static_cast<float>(i), 480.0f), 31.0f, 0.0f, 1.0f, 0);
        bearings.push_back(Vec3_t(0.0, 0.0, 1.0));
        bow_feat_vec[i].push_back(i);
    }
    data::bow_vector bow_vec;
    data::frame_observation obs(descs, kps, bearings, stereo_x_right, depths);
    return data::keyframe::make_keyframe(id, static_cast<double>(id), Mat44_t::Identity(), camera, orb_params, obs, bow_vec, bow_feat_vec);
}

void set_spanning_parent(const std::shared_ptr<data::keyframe>& child,
                         const std::shared_ptr<data::keyframe>& parent) {
    child->graph_node_->set_spanning_parent(parent);
    parent->graph_node_->add_spanning_child(child);
}

} // namespace

TEST(local_map_cleaner, zero_valid_observations_does_not_divide_by_zero_or_erase) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);
    data::map_database map_db(5);

    auto kf_root = make_dummy_keyframe(0u, 10u, &camera, &orb_params);
    kf_root->graph_node_->set_spanning_root(kf_root);
    auto kf_empty = make_dummy_keyframe(10u, 10u, &camera, &orb_params);
    auto kf_cur = make_dummy_keyframe(20u, 10u, &camera, &orb_params);
    set_spanning_parent(kf_empty, kf_root);
    set_spanning_parent(kf_cur, kf_root);
    map_db.add_keyframe(kf_root);
    map_db.add_keyframe(kf_empty);
    map_db.add_keyframe(kf_cur);
    bow_db.add_keyframe(kf_root);
    bow_db.add_keyframe(kf_empty);
    bow_db.add_keyframe(kf_cur);

    // Connect kf_empty and kf_cur via covisibility graph with no live landmarks
    kf_cur->graph_node_->add_connection(kf_empty, 10u);
    kf_empty->graph_node_->add_connection(kf_cur, 10u);

    YAML::Node cfg;
    module::local_map_cleaner cleaner(cfg, &map_db, &bow_db);

    unsigned int num_valid = 99u;
    unsigned int num_redundant = 99u;
    cleaner.count_redundant_observations(kf_empty, num_valid, num_redundant);
    EXPECT_EQ(num_valid, 0u);
    EXPECT_EQ(num_redundant, 0u);

    EXPECT_EQ(cleaner.remove_redundant_keyframes(kf_cur), 0u);
    EXPECT_FALSE(kf_empty->will_be_erased());
}

TEST(local_map_cleaner, protects_root_cannot_be_erased_fixed_map_and_marker_keyframes) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);
    data::map_database map_db(5);

    const unsigned int num_lms = 10u;
    auto kf_root = make_dummy_keyframe(0u, num_lms, &camera, &orb_params);
    kf_root->graph_node_->set_spanning_root(kf_root);
    auto kf_fixed = make_dummy_keyframe(10u, num_lms, &camera, &orb_params);
    auto kf_locked = make_dummy_keyframe(21u, num_lms, &camera, &orb_params);
    auto kf_marker = make_dummy_keyframe(22u, num_lms, &camera, &orb_params);
    auto kf_normal = make_dummy_keyframe(23u, num_lms, &camera, &orb_params);
    auto kf_cur = make_dummy_keyframe(30u, num_lms, &camera, &orb_params);

    std::vector<std::shared_ptr<data::keyframe>> all_kfs{
        kf_root, kf_fixed, kf_locked, kf_marker, kf_normal, kf_cur};
    for (size_t i = 1; i < all_kfs.size(); ++i) {
        set_spanning_parent(all_kfs[i], kf_root);
    }
    for (const auto& kf : all_kfs) {
        map_db.add_keyframe(kf);
        bow_db.add_keyframe(kf);
    }

    // Share 10 landmarks (octave 0) across all 6 keyframes so every pair is covisible (weight 10 >= 5)
    for (unsigned int i = 0; i < num_lms; ++i) {
        auto lm = std::make_shared<data::landmark>(i, Vec3_t(0.0, 0.0, 5.0 + static_cast<double>(i)), kf_root);
        for (const auto& kf : all_kfs) {
            lm->connect_to_keyframe(kf, i);
        }
        lm->compute_descriptor();
        lm->update_mean_normal_and_obs_scale_variance();
        map_db.add_landmark(lm);
    }
    for (const auto& kf : all_kfs) {
        kf->graph_node_->update_connections(map_db.get_min_num_shared_lms());
    }

    // Mark protections: fixed_kf_thr=20 protects kf_root(0) and kf_fixed(10)
    map_db.next_keyframe_id_ = 20u;
    map_db.set_fixed_keyframe_id_threshold();
    kf_locked->set_not_to_be_erased();
    eigen_alloc_vector<Vec3_t> corners(4, Vec3_t::Zero());
    auto mkr = std::make_shared<data::marker>(corners, 0u, nullptr);
    kf_marker->add_marker(mkr);

    YAML::Node cfg;
    module::local_map_cleaner cleaner(cfg, &map_db, &bow_db);

    EXPECT_EQ(cleaner.remove_redundant_keyframes(kf_cur), 1u);
    EXPECT_TRUE(kf_normal->will_be_erased());
    EXPECT_FALSE(kf_root->will_be_erased());
    EXPECT_FALSE(kf_fixed->will_be_erased());
    EXPECT_FALSE(kf_locked->will_be_erased());
    EXPECT_FALSE(kf_marker->will_be_erased());
}

TEST(local_map_cleaner, count_redundant_observations_skips_erased_neighbor_keyframes) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);
    data::map_database map_db(5);

    auto kf_root = make_dummy_keyframe(0u, 1u, &camera, &orb_params);
    kf_root->graph_node_->set_spanning_root(kf_root);
    auto kf_1 = make_dummy_keyframe(1u, 1u, &camera, &orb_params);
    auto kf_2 = make_dummy_keyframe(2u, 1u, &camera, &orb_params);
    auto kf_erased = make_dummy_keyframe(3u, 1u, &camera, &orb_params);
    auto kf_expired = make_dummy_keyframe(4u, 1u, &camera, &orb_params);
    set_spanning_parent(kf_1, kf_root);
    set_spanning_parent(kf_2, kf_root);
    set_spanning_parent(kf_erased, kf_root);
    map_db.add_keyframe(kf_root);
    map_db.add_keyframe(kf_1);
    map_db.add_keyframe(kf_2);
    map_db.add_keyframe(kf_erased);
    bow_db.add_keyframe(kf_root);
    bow_db.add_keyframe(kf_1);
    bow_db.add_keyframe(kf_2);
    bow_db.add_keyframe(kf_erased);

    // 3 live observers (kf_root, kf_1, kf_2) + 1 erased + 1 expired weak_ptr kept in lm->observations_
    auto lm = std::make_shared<data::landmark>(0u, Vec3_t(0.0, 0.0, 5.0), kf_root);
    lm->connect_to_keyframe(kf_root, 0u);
    lm->connect_to_keyframe(kf_1, 0u);
    lm->connect_to_keyframe(kf_2, 0u);
    lm->add_observation(kf_erased, 0u);
    lm->add_observation(kf_expired, 0u);
    map_db.add_landmark(lm);

    // Mark kf_erased as will_be_erased and expire kf_expired without removing their observation entries
    kf_erased->prepare_for_erasing(&map_db, &bow_db);
    ASSERT_TRUE(kf_erased->will_be_erased());
    kf_expired.reset();

    YAML::Node cfg;
    module::local_map_cleaner cleaner(cfg, &map_db, &bow_db);

    unsigned int num_valid = 0u;
    unsigned int num_redundant = 0u;
    cleaner.count_redundant_observations(kf_root, num_valid, num_redundant);
    EXPECT_EQ(num_valid, 1u);
    // Only 2 live neighbor keyframes (kf_1, kf_2) remain (< num_better_obs_thr = 3)
    EXPECT_EQ(num_redundant, 0u);
}

TEST(local_map_cleaner, remove_invalid_landmarks_handles_null_fixed_map_and_overflow_age) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);
    data::map_database map_db(5);

    auto kf_fixed = make_dummy_keyframe(10u, 1u, &camera, &orb_params);
    auto kf_fresh = make_dummy_keyframe(25u, 1u, &camera, &orb_params);
    auto kf_overflow = make_dummy_keyframe(std::numeric_limits<unsigned int>::max() - 1u, 1u, &camera, &orb_params);

    map_db.next_keyframe_id_ = 20u;
    map_db.set_fixed_keyframe_id_threshold();

    // Fixed-map LM with observed_ratio = 0.1 < 0.3 must NOT be erased
    auto lm_fixed = std::make_shared<data::landmark>(0u, 10u, Vec3_t(0.0, 0.0, 5.0), kf_fixed, 10u, 1u);
    // Fresh non-fixed LM with observed_ratio = 0.1 < 0.3 MUST be erased
    auto lm_bad = std::make_shared<data::landmark>(1u, 25u, Vec3_t(0.0, 0.0, 5.0), kf_fresh, 10u, 1u);
    // Fresh non-fixed LM with high first_keyfrm_id_ near UINT_MAX and good observed_ratio must NOT overflow-evict
    auto lm_overflow = std::make_shared<data::landmark>(2u, std::numeric_limits<unsigned int>::max() - 1u, Vec3_t(0.0, 0.0, 5.0), kf_overflow, 10u, 10u);

    map_db.add_landmark(lm_fixed);
    map_db.add_landmark(lm_bad);
    map_db.add_landmark(lm_overflow);

    YAML::Node cfg;
    module::local_map_cleaner cleaner(cfg, &map_db, &bow_db);

    std::shared_ptr<data::landmark> null_lm;
    cleaner.add_fresh_landmark(null_lm);
    cleaner.add_fresh_landmark(lm_fixed);
    cleaner.add_fresh_landmark(lm_bad);
    cleaner.add_fresh_landmark(lm_overflow);

    EXPECT_EQ(cleaner.remove_invalid_landmarks(5u), 1u);
    EXPECT_FALSE(lm_fixed->will_be_erased());
    EXPECT_TRUE(lm_bad->will_be_erased());
    EXPECT_FALSE(lm_overflow->will_be_erased());

    // Verify lm_overflow remained in fresh_landmarks_ (was not evicted by unsigned wraparound)
    lm_overflow->increase_num_observable(100u);
    EXPECT_EQ(cleaner.remove_invalid_landmarks(6u), 1u);
    EXPECT_TRUE(lm_overflow->will_be_erased());
}
