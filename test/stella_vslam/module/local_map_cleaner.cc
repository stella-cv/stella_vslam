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
#include "stella_vslam/util/diagnostic_counters.h"

#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <limits>
#include <yaml-cpp/yaml.h>

using namespace stella_vslam;

namespace {

std::shared_ptr<data::keyframe> make_dummy_keyframe(
    unsigned int id,
    unsigned int num_kps,
    camera::base* camera,
    const feature::orb_params* orb_params,
    const Vec3_t& pos_wc = Vec3_t::Zero()) {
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
    Mat44_t pose_cw = Mat44_t::Identity();
    pose_cw.block<3, 1>(0, 3) = -pos_wc;
    return data::keyframe::make_keyframe(id, static_cast<double>(id), pose_cw, camera, orb_params, obs, bow_vec, bow_feat_vec);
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
    // Exact half-open boundary [0, fixed_kf_thr=20): id 19 protected, id 20 erasable
    auto kf_fixed_edge = make_dummy_keyframe(19u, num_lms, &camera, &orb_params);
    auto kf_new_edge = make_dummy_keyframe(20u, num_lms, &camera, &orb_params);
    auto kf_locked = make_dummy_keyframe(21u, num_lms, &camera, &orb_params);
    auto kf_marker = make_dummy_keyframe(22u, num_lms, &camera, &orb_params);
    auto kf_normal = make_dummy_keyframe(23u, num_lms, &camera, &orb_params);
    auto kf_cur = make_dummy_keyframe(30u, num_lms, &camera, &orb_params);

    std::vector<std::shared_ptr<data::keyframe>> all_kfs{
        kf_root, kf_fixed_edge, kf_new_edge, kf_locked, kf_marker, kf_normal, kf_cur};
    for (size_t i = 1; i < all_kfs.size(); ++i) {
        set_spanning_parent(all_kfs[i], kf_root);
    }
    for (const auto& kf : all_kfs) {
        map_db.add_keyframe(kf);
        bow_db.add_keyframe(kf);
    }

    // Share 10 landmarks (octave 0) across all 7 keyframes so every pair is covisible (weight 10 >= 5)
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

    // Mark protections: fixed_kf_thr=20 protects kf_root(0) and kf_fixed_edge(19), not kf_new_edge(20)
    map_db.next_keyframe_id_ = 20u;
    map_db.set_fixed_keyframe_id_threshold();
    kf_locked->set_not_to_be_erased();
    eigen_alloc_vector<Vec3_t> corners(4, Vec3_t::Zero());
    auto mkr = std::make_shared<data::marker>(corners, 0u, nullptr);
    kf_marker->add_marker(mkr);

    YAML::Node cfg;
    module::local_map_cleaner cleaner(cfg, &map_db, &bow_db);

    const uint64_t erased_before = util::diagnostic_counters::instance().cleaner_redundant_kfs_erased.load();
    EXPECT_EQ(cleaner.remove_redundant_keyframes(kf_cur), 2u);
    const uint64_t erased_after = util::diagnostic_counters::instance().cleaner_redundant_kfs_erased.load();
    EXPECT_EQ(erased_after - erased_before, 2u);

    EXPECT_TRUE(kf_new_edge->will_be_erased());
    EXPECT_TRUE(kf_normal->will_be_erased());
    EXPECT_FALSE(kf_root->will_be_erased());
    EXPECT_FALSE(kf_fixed_edge->will_be_erased());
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

    auto kf_fixed_edge = make_dummy_keyframe(19u, 1u, &camera, &orb_params);
    auto kf_new_edge = make_dummy_keyframe(20u, 1u, &camera, &orb_params);
    auto kf_overflow = make_dummy_keyframe(std::numeric_limits<unsigned int>::max() - 1u, 1u, &camera, &orb_params);

    map_db.next_keyframe_id_ = 20u;
    map_db.set_fixed_keyframe_id_threshold();

    // Exact half-open boundary [0, fixed_kf_thr=20): id 19 protected, id 20 erasable
    auto lm_fixed_edge = std::make_shared<data::landmark>(0u, 19u, Vec3_t(0.0, 0.0, 5.0), kf_fixed_edge, 10u, 1u);
    auto lm_new_edge = std::make_shared<data::landmark>(1u, 20u, Vec3_t(0.0, 0.0, 5.0), kf_new_edge, 10u, 1u);
    // Fresh non-fixed LM with high first_keyfrm_id_ near UINT_MAX and good observed_ratio must NOT overflow-evict
    auto lm_overflow = std::make_shared<data::landmark>(2u, std::numeric_limits<unsigned int>::max() - 1u, Vec3_t(0.0, 0.0, 5.0), kf_overflow, 10u, 10u);

    map_db.add_landmark(lm_fixed_edge);
    map_db.add_landmark(lm_new_edge);
    map_db.add_landmark(lm_overflow);

    YAML::Node cfg;
    module::local_map_cleaner cleaner(cfg, &map_db, &bow_db);

    std::shared_ptr<data::landmark> null_lm;
    cleaner.add_fresh_landmark(null_lm);
    cleaner.add_fresh_landmark(lm_fixed_edge);
    cleaner.add_fresh_landmark(lm_new_edge);
    cleaner.add_fresh_landmark(lm_overflow);

    EXPECT_EQ(cleaner.remove_invalid_landmarks(5u), 1u);
    EXPECT_FALSE(lm_fixed_edge->will_be_erased());
    EXPECT_TRUE(lm_new_edge->will_be_erased());
    EXPECT_FALSE(lm_overflow->will_be_erased());

    // Verify lm_overflow remained in fresh_landmarks_ (was not evicted by unsigned wraparound)
    lm_overflow->increase_num_observable(100u);
    EXPECT_EQ(cleaner.remove_invalid_landmarks(6u), 1u);
    EXPECT_TRUE(lm_overflow->will_be_erased());
}

TEST(local_map_cleaner, single_scale_distance_ratio_distinguishes_near_and_far_observers) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_single("test_orb_1", 1.2f, 1, 20, 7);
    feature::orb_params orb_multi("test_orb_8", 1.2f, 8, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);
    data::map_database map_db(5);

    const unsigned int num_lms = 10u;
    auto kf_target = make_dummy_keyframe(0u, num_lms, &camera, &orb_single, Vec3_t(0.0, 0.0, 0.0));
    kf_target->graph_node_->set_spanning_root(kf_target);

    // 3 far neighbors at (0, 0, -5): dist to LM (0, 0, 5) is 10m > 1.2 * 5m = 6m
    std::vector<std::shared_ptr<data::keyframe>> far_kfs{
        make_dummy_keyframe(1u, num_lms, &camera, &orb_single, Vec3_t(0.0, 0.0, -5.0)),
        make_dummy_keyframe(2u, num_lms, &camera, &orb_single, Vec3_t(0.0, 0.0, -5.0)),
        make_dummy_keyframe(3u, num_lms, &camera, &orb_single, Vec3_t(0.0, 0.0, -5.0))};
    for (const auto& kf : far_kfs) {
        set_spanning_parent(kf, kf_target);
    }
    for (unsigned int i = 0; i < num_lms; ++i) {
        auto lm = std::make_shared<data::landmark>(i, Vec3_t(0.0, 0.0, 5.0), kf_target);
        lm->connect_to_keyframe(kf_target, i);
        for (const auto& kf : far_kfs) {
            lm->connect_to_keyframe(kf, i);
        }
        map_db.add_landmark(lm);
    }

    YAML::Node cfg_dist;
    cfg_dist["redundant_obs_dist_margin"] = 1.2;
    module::local_map_cleaner cleaner_dist(cfg_dist, &map_db, &bow_db);

    YAML::Node cfg_legacy;
    cfg_legacy["redundant_obs_dist_margin"] = 0.0;
    module::local_map_cleaner cleaner_legacy(cfg_legacy, &map_db, &bow_db);

    unsigned int num_valid = 0u;
    unsigned int num_redundant = 0u;
    cleaner_dist.count_redundant_observations(kf_target, num_valid, num_redundant);
    EXPECT_EQ(num_valid, num_lms);
    EXPECT_EQ(num_redundant, 0u);

    cleaner_legacy.count_redundant_observations(kf_target, num_valid, num_redundant);
    EXPECT_EQ(num_valid, num_lms);
    EXPECT_EQ(num_redundant, num_lms);

    // Invalid YAML values (NaN, +Inf, negative) fall back to 0.0 (legacy octave check)
    for (double bad_val : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -1.0}) {
        YAML::Node cfg_bad;
        cfg_bad["redundant_obs_dist_margin"] = bad_val;
        cfg_bad["max_keyfrm_gap_dist"] = bad_val;
        module::local_map_cleaner cleaner_bad(cfg_bad, &map_db, &bow_db);
        cleaner_bad.count_redundant_observations(kf_target, num_valid, num_redundant);
        EXPECT_EQ(num_redundant, num_lms);
    }

    // Move the 3 neighbors close to (0, 0, -0.5): dist to LM (0, 0, 5) is 5.5m <= 1.2 * 5m = 6m
    for (const auto& kf : far_kfs) {
        Mat44_t pose_cw = Mat44_t::Identity();
        pose_cw.block<3, 1>(0, 3) = Vec3_t(0.0, 0.0, 0.5);
        kf->set_pose_cw(pose_cw);
    }
    cleaner_dist.count_redundant_observations(kf_target, num_valid, num_redundant);
    EXPECT_EQ(num_valid, num_lms);
    EXPECT_EQ(num_redundant, num_lms);

    // Multi-scale keyframes (num_levels_ = 8) retain legacy octave check even when margin > 0
    auto kf_multi = make_dummy_keyframe(10u, num_lms, &camera, &orb_multi, Vec3_t(0.0, 0.0, 0.0));
    kf_multi->graph_node_->set_spanning_root(kf_multi);
    std::vector<std::shared_ptr<data::keyframe>> multi_far_kfs{
        make_dummy_keyframe(11u, num_lms, &camera, &orb_multi, Vec3_t(0.0, 0.0, -50.0)),
        make_dummy_keyframe(12u, num_lms, &camera, &orb_multi, Vec3_t(0.0, 0.0, -50.0)),
        make_dummy_keyframe(13u, num_lms, &camera, &orb_multi, Vec3_t(0.0, 0.0, -50.0))};
    for (unsigned int i = 0; i < num_lms; ++i) {
        auto lm = std::make_shared<data::landmark>(100u + i, Vec3_t(0.0, 0.0, 5.0), kf_multi);
        lm->connect_to_keyframe(kf_multi, i);
        for (const auto& kf : multi_far_kfs) {
            lm->connect_to_keyframe(kf, i);
        }
    }
    cleaner_dist.count_redundant_observations(kf_multi, num_valid, num_redundant);
    EXPECT_EQ(num_redundant, num_lms);

    // Zero distance (lm_pos == cur_cam_center) is handled safely (no NaN, conservative)
    auto kf_zero = make_dummy_keyframe(20u, 1u, &camera, &orb_single, Vec3_t(0.0, 0.0, 0.0));
    auto lm_zero = std::make_shared<data::landmark>(200u, Vec3_t(0.0, 0.0, 0.0), kf_zero);
    lm_zero->connect_to_keyframe(kf_zero, 0u);
    for (const auto& kf : far_kfs) {
        lm_zero->connect_to_keyframe(kf, 0u);
    }
    cleaner_dist.count_redundant_observations(kf_zero, num_valid, num_redundant);
    EXPECT_EQ(num_valid, 1u);
    EXPECT_EQ(num_redundant, 0u);
}

TEST(local_map_cleaner, max_keyfrm_gap_dist_prevents_chained_culling_gaps) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    const unsigned int num_lms = 10u;

    YAML::Node cfg;
    cfg["max_keyfrm_gap_dist"] = 0.6;
    cfg["redundant_obs_dist_margin"] = 0.0;

    // Sub-test 1: isolated redundant KF at x=2.0 with nearest covisible neighbor at x=0.0 (> 0.6m)
    {
        data::bow_vocabulary bow_vocab;
        data::bow_database bow_db(&bow_vocab);
        data::map_database map_db(5);

        auto kf_root = make_dummy_keyframe(0u, num_lms, &camera, &orb_params, Vec3_t(0.0, 0.0, 0.0));
        kf_root->graph_node_->set_spanning_root(kf_root);
        auto kf_a = make_dummy_keyframe(1u, num_lms, &camera, &orb_params, Vec3_t(0.0, 0.0, 0.0));
        auto kf_b = make_dummy_keyframe(2u, num_lms, &camera, &orb_params, Vec3_t(0.0, 0.0, 0.0));
        auto kf_iso = make_dummy_keyframe(10u, num_lms, &camera, &orb_params, Vec3_t(2.0, 0.0, 0.0));
        auto kf_cur = make_dummy_keyframe(20u, num_lms, &camera, &orb_params, Vec3_t(0.0, 0.0, 0.0));
        std::vector<std::shared_ptr<data::keyframe>> kfs{kf_root, kf_a, kf_b, kf_iso, kf_cur};
        for (size_t i = 1; i < kfs.size(); ++i) {
            set_spanning_parent(kfs[i], kf_root);
        }
        for (const auto& kf : kfs) {
            map_db.add_keyframe(kf);
            bow_db.add_keyframe(kf);
        }
        for (unsigned int i = 0; i < num_lms; ++i) {
            auto lm = std::make_shared<data::landmark>(i, Vec3_t(0.0, 0.0, 5.0), kf_root);
            for (const auto& kf : kfs) {
                lm->connect_to_keyframe(kf, i);
            }
            lm->compute_descriptor();
            lm->update_mean_normal_and_obs_scale_variance();
            map_db.add_landmark(lm);
        }
        for (const auto& kf : kfs) {
            kf->graph_node_->update_connections(map_db.get_min_num_shared_lms());
        }

        kf_a->set_not_to_be_erased();
        kf_b->set_not_to_be_erased();
        module::local_map_cleaner cleaner(cfg, &map_db, &bow_db);
        EXPECT_EQ(cleaner.remove_redundant_keyframes(kf_cur), 0u);
        EXPECT_FALSE(kf_iso->will_be_erased());

        // Move kf_b to x=1.8 (0.2m <= 0.6m from kf_iso): kf_iso may now be erased
        Mat44_t pose_cw = Mat44_t::Identity();
        pose_cw.block<3, 1>(0, 3) = Vec3_t(-1.8, 0.0, 0.0);
        kf_b->set_pose_cw(pose_cw);
        EXPECT_EQ(cleaner.remove_redundant_keyframes(kf_cur), 1u);
        EXPECT_TRUE(kf_iso->will_be_erased());
    }

    // Sub-test 2 (non-vacuous): pair {kf_1(1.0), kf_2(1.2)} isolated from kf_0(0.0) and kf_cur(3.0)
    // by >= 1.0m, with 3 locked distant anchors keeping num_observations >= 4 regardless of culling.
    auto run_pair_test = [&](double max_gap) -> unsigned int {
        data::bow_vocabulary bow_vocab;
        data::bow_database bow_db(&bow_vocab);
        data::map_database map_db(5);

        auto kf_root = make_dummy_keyframe(0u, num_lms, &camera, &orb_params, Vec3_t(0.0, 0.0, 0.0));
        kf_root->graph_node_->set_spanning_root(kf_root);
        auto kf_anc_1 = make_dummy_keyframe(1u, num_lms, &camera, &orb_params, Vec3_t(100.0, 0.0, 0.0));
        auto kf_anc_2 = make_dummy_keyframe(2u, num_lms, &camera, &orb_params, Vec3_t(100.0, 0.0, 0.0));
        auto kf_anc_3 = make_dummy_keyframe(3u, num_lms, &camera, &orb_params, Vec3_t(100.0, 0.0, 0.0));
        auto kf_1 = make_dummy_keyframe(10u, num_lms, &camera, &orb_params, Vec3_t(1.0, 0.0, 0.0));
        auto kf_2 = make_dummy_keyframe(11u, num_lms, &camera, &orb_params, Vec3_t(1.2, 0.0, 0.0));
        auto kf_cur = make_dummy_keyframe(20u, num_lms, &camera, &orb_params, Vec3_t(3.0, 0.0, 0.0));
        std::vector<std::shared_ptr<data::keyframe>> kfs{
            kf_root, kf_anc_1, kf_anc_2, kf_anc_3, kf_1, kf_2, kf_cur};
        for (size_t i = 1; i < kfs.size(); ++i) {
            set_spanning_parent(kfs[i], kf_root);
        }
        for (const auto& kf : kfs) {
            map_db.add_keyframe(kf);
            bow_db.add_keyframe(kf);
        }
        for (unsigned int i = 0; i < num_lms; ++i) {
            auto lm = std::make_shared<data::landmark>(i, Vec3_t(1.0, 0.0, 5.0), kf_root);
            for (const auto& kf : kfs) {
                lm->connect_to_keyframe(kf, i);
            }
            lm->compute_descriptor();
            lm->update_mean_normal_and_obs_scale_variance();
            map_db.add_landmark(lm);
        }
        for (const auto& kf : kfs) {
            kf->graph_node_->update_connections(map_db.get_min_num_shared_lms());
        }
        kf_anc_1->set_not_to_be_erased();
        kf_anc_2->set_not_to_be_erased();
        kf_anc_3->set_not_to_be_erased();

        YAML::Node test_cfg;
        test_cfg["max_keyfrm_gap_dist"] = max_gap;
        test_cfg["redundant_obs_dist_margin"] = 0.0;
        module::local_map_cleaner cleaner(test_cfg, &map_db, &bow_db);
        return cleaner.remove_redundant_keyframes(kf_cur);
    };

    // Baseline without gap guard erases both kf_1 and kf_2
    EXPECT_EQ(run_pair_test(0.0), 2u);
    // With max_keyfrm_gap_dist=0.6, the first erased partner leaves the survivor isolated (> 0.6m) so only 1 is erased
    EXPECT_EQ(run_pair_test(0.6), 1u);
}

TEST(local_map_cleaner, global_culling_removes_past_stranded_kfs_and_respects_protections_and_cap) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);
    data::map_database map_db(5);

    const unsigned int num_lms = 10u;
    auto kf_root = make_dummy_keyframe(0u, num_lms, &camera, &orb_params);
    kf_root->graph_node_->set_spanning_root(kf_root);
    auto kf_fixed = make_dummy_keyframe(19u, num_lms, &camera, &orb_params);
    auto kf_locked = make_dummy_keyframe(20u, num_lms, &camera, &orb_params);
    auto kf_marker = make_dummy_keyframe(21u, num_lms, &camera, &orb_params);
    auto kf_old_1 = make_dummy_keyframe(22u, num_lms, &camera, &orb_params);
    auto kf_old_2 = make_dummy_keyframe(23u, num_lms, &camera, &orb_params);
    auto kf_old_3 = make_dummy_keyframe(24u, num_lms, &camera, &orb_params);
    // Redundant KF within window_size_not_to_remove (= 2) of cur_keyfrm_id (= 100)
    auto kf_recent = make_dummy_keyframe(99u, num_lms, &camera, &orb_params);
    // Disconnected current KF sharing no landmarks with the old cluster
    auto kf_cur = make_dummy_keyframe(100u, num_lms, &camera, &orb_params);

    std::vector<std::shared_ptr<data::keyframe>> cluster_kfs{
        kf_root, kf_fixed, kf_locked, kf_marker, kf_old_1, kf_old_2, kf_old_3, kf_recent};
    for (size_t i = 1; i < cluster_kfs.size(); ++i) {
        set_spanning_parent(cluster_kfs[i], kf_root);
    }
    set_spanning_parent(kf_cur, kf_root);
    for (const auto& kf : cluster_kfs) {
        map_db.add_keyframe(kf);
        bow_db.add_keyframe(kf);
    }
    map_db.add_keyframe(kf_cur);
    bow_db.add_keyframe(kf_cur);

    for (unsigned int i = 0; i < num_lms; ++i) {
        auto lm = std::make_shared<data::landmark>(i, Vec3_t(0.0, 0.0, 5.0), kf_root);
        for (const auto& kf : cluster_kfs) {
            lm->connect_to_keyframe(kf, i);
        }
        lm->compute_descriptor();
        lm->update_mean_normal_and_obs_scale_variance();
        map_db.add_landmark(lm);
    }
    for (const auto& kf : cluster_kfs) {
        kf->graph_node_->update_connections(map_db.get_min_num_shared_lms());
    }

    map_db.next_keyframe_id_ = 20u;
    map_db.set_fixed_keyframe_id_threshold();
    kf_locked->set_not_to_be_erased();
    eigen_alloc_vector<Vec3_t> corners(4, Vec3_t::Zero());
    auto mkr = std::make_shared<data::marker>(corners, 0u, nullptr);
    kf_marker->add_marker(mkr);

    YAML::Node cfg;
    module::local_map_cleaner cleaner(cfg, &map_db, &bow_db);

    // Local covisibility culling from disconnected kf_cur removes nothing
    EXPECT_EQ(cleaner.remove_redundant_keyframes(kf_cur), 0u);

    // Global culling with max_to_remove=1 skips protected KFs (0,19,20,21) and removes kf_old_1(22) first
    EXPECT_EQ(cleaner.remove_redundant_keyframes_global(100u, true, 1u), 1u);
    EXPECT_TRUE(kf_old_1->will_be_erased());
    EXPECT_FALSE(kf_root->will_be_erased());
    EXPECT_FALSE(kf_fixed->will_be_erased());
    EXPECT_FALSE(kf_locked->will_be_erased());
    EXPECT_FALSE(kf_marker->will_be_erased());
    EXPECT_FALSE(kf_recent->will_be_erased());

    // Unlimited global culling with protect_recent_window=true removes kf_old_2(23), kf_old_3(24) and keeps kf_recent(99)
    EXPECT_EQ(cleaner.remove_redundant_keyframes_global(100u, true, 0u), 2u);
    EXPECT_TRUE(kf_old_2->will_be_erased());
    EXPECT_TRUE(kf_old_3->will_be_erased());
    EXPECT_FALSE(kf_recent->will_be_erased());
    EXPECT_FALSE(kf_root->will_be_erased());
    EXPECT_FALSE(kf_fixed->will_be_erased());
    EXPECT_FALSE(kf_locked->will_be_erased());
    EXPECT_FALSE(kf_marker->will_be_erased());

    // Disabling protect_recent_window allows removing kf_recent(99) while all 4 protected observers remain
    EXPECT_EQ(cleaner.remove_redundant_keyframes_global(100u, false, 0u), 1u);
    EXPECT_TRUE(kf_recent->will_be_erased());
}
