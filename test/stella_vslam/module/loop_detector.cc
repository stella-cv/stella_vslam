#include "stella_vslam/camera/equirectangular.h"
#include "stella_vslam/data/bow_database.h"
#include "stella_vslam/data/bow_vocabulary.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/feature/orb_params.h"
#include "stella_vslam/module/loop_detector.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <yaml-cpp/yaml.h>

using namespace stella_vslam;

namespace {

std::shared_ptr<data::keyframe> make_dummy_keyframe(
    unsigned int id,
    const Mat44_t& pose_cw,
    camera::base* camera,
    const feature::orb_params* orb_params,
    const data::bow_vector& bow_vec) {
    cv::Mat descs = cv::Mat::zeros(1, 32, CV_8U);
    std::vector<cv::KeyPoint> kps;
    kps.emplace_back(cv::Point2f(960.0f, 480.0f), 31.0f, 0.0f, 1.0f, 0);
    eigen_alloc_vector<Vec3_t> bearings;
    bearings.push_back(Vec3_t(0.0, 0.0, 1.0));
    std::vector<float> stereo_x_right(1, -1.0f);
    std::vector<float> depths(1, -1.0f);
    data::bow_feature_vector bow_feat_vec;
    bow_feat_vec[0].push_back(0u);
    data::frame_observation obs(descs, kps, bearings, stereo_x_right, depths);
    return data::keyframe::make_keyframe(id, static_cast<double>(id), pose_cw, camera, orb_params, obs, bow_vec, bow_feat_vec);
}

data::bow_vector make_bow_vec(const std::vector<std::pair<unsigned int, double>>& entries) {
    data::bow_vector bv;
    for (size_t i = 0; i < entries.size(); ++i) {
#ifdef USE_DBOW2
        bv.addWeight(entries[i].first, entries[i].second);
#else
        bv[entries[i].first].var = static_cast<float>(entries[i].second);
#endif
    }
    return bv;
}

std::shared_ptr<data::keyframe> make_sphere_keyframe(
    unsigned int id,
    const Vec3_t& t_wc,
    double lm_radius,
    unsigned int& next_lm_id,
    camera::base* camera,
    const feature::orb_params* orb_params,
    const data::bow_vector& bow_vec,
    unsigned int num_lms = 60u) {
    Mat44_t pose_cw = Mat44_t::Identity();
    pose_cw.block<3, 1>(0, 3) = -t_wc;

    cv::Mat descs = cv::Mat::zeros(static_cast<int>(num_lms), 32, CV_8U);
    std::vector<cv::KeyPoint> kps;
    kps.reserve(num_lms);
    eigen_alloc_vector<Vec3_t> bearings;
    bearings.reserve(num_lms);
    std::vector<float> stereo_x_right(num_lms, -1.0f);
    std::vector<float> depths(num_lms, -1.0f);
    data::bow_feature_vector bow_feat_vec;

    // Golden-angle Fibonacci sphere for well-conditioned PnP / Sim3 geometry
    const double golden_angle = M_PI * (3.0 - std::sqrt(5.0));
    std::vector<Vec3_t> lm_positions;
    lm_positions.reserve(num_lms);
    for (unsigned int i = 0; i < num_lms; ++i) {
        // Unique 256-bit binary descriptors: each of 6 index bits drives >= 5 bytes (>= 40-bit pairwise Hamming distance)
        for (int b = 0; b < 32; ++b) {
            descs.at<uint8_t>(static_cast<int>(i), b) = ((i >> (b % 6)) & 1u) ? 0xFF : 0x00;
        }
        const double y = 1.0 - (2.0 * (static_cast<double>(i) + 0.5)) / static_cast<double>(num_lms);
        const double r = std::sqrt(std::max(0.0, 1.0 - y * y));
        const double theta = golden_angle * static_cast<double>(i);
        const Vec3_t bearing(r * std::cos(theta), y, r * std::sin(theta));
        const cv::Point2f pt = camera->convert_bearing_to_point(bearing);
        kps.emplace_back(pt, 31.0f, 0.0f, 1.0f, 0);
        bearings.push_back(bearing);
        bow_feat_vec[i].push_back(i);
        lm_positions.push_back(t_wc + lm_radius * bearing);
    }

    data::frame_observation obs(descs, kps, bearings, stereo_x_right, depths);
    auto kf = data::keyframe::make_keyframe(id, static_cast<double>(id), pose_cw, camera, orb_params, obs, bow_vec, bow_feat_vec);

    for (unsigned int i = 0; i < num_lms; ++i) {
        auto lm = std::make_shared<data::landmark>(next_lm_id++, lm_positions[i], kf);
        lm->connect_to_keyframe(kf, i);
        lm->compute_descriptor();
        lm->update_mean_normal_and_obs_scale_variance();
    }
    return kf;
}

} // namespace

TEST(loop_detector, bfs_graph_distance_uses_shortest_hop_across_loop_edge) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);

    const data::bow_vector shared_bv = make_bow_vec({std::make_pair(1u, 1.0), std::make_pair(2u, 1.0)});
    Mat44_t pose = Mat44_t::Identity();

    // Build spanning chain KF10 - KF11 - KF12 - KF13 - KF14 - KF15 with a loop edge KF10 - KF15
    // Shortest hop distance from KF15 to KF10 is 1 (via loop edge), whereas DFS via spanning tree would see 5.
    std::vector<std::shared_ptr<data::keyframe>> chain;
    for (unsigned int i = 0; i < 6; ++i) {
        auto kf = make_dummy_keyframe(10u + i, pose, &camera, &orb_params, shared_bv);
        if (i > 0) {
            kf->graph_node_->set_spanning_parent(chain[i - 1]);
            chain[i - 1]->graph_node_->add_spanning_child(kf);
        }
        chain.push_back(kf);
    }
    chain.front()->graph_node_->add_loop_edge(chain.back());
    chain.back()->graph_node_->add_loop_edge(chain.front());

    // Put only KF10 (loop hop 1) and a truly distant KF100 into bow_db so we directly test
    // that BFS rejects KF10 via the loop edge while keeping KF100.
    auto kf_far = make_dummy_keyframe(100u, pose, &camera, &orb_params, shared_bv);
    bow_db.add_keyframe(chain.front());
    bow_db.add_keyframe(kf_far);

    // Note: min_continuity=0 allows immediate candidate adoption on first query.
    // With no covisibilities, min_score=1.0; shared_bv dot product is 2.0 >= 1.0.
    // Query KF15 with min_distance_on_graph=2: KF10 (loop hop 1) must be rejected while KF100 must remain.
    YAML::Node cfg;
    cfg["enabled"] = true;
    cfg["reject_by_graph_distance"] = true;
    cfg["min_distance_on_graph"] = 2;
    cfg["min_continuity"] = 0;
    cfg["num_common_words_thr_ratio"] = 0.5f;

    module::loop_detector detector(&bow_db, &bow_vocab, cfg, false);
    detector.set_current_keyframe(chain.back());
    EXPECT_TRUE(detector.detect_loop_candidates());

    data::bow_database bow_db_only_loop(&bow_vocab);
    bow_db_only_loop.add_keyframe(chain.front());
    module::loop_detector detector_only_loop(&bow_db_only_loop, &bow_vocab, cfg, false);
    detector_only_loop.set_current_keyframe(chain.back());
    EXPECT_FALSE(detector_only_loop.detect_loop_candidates());
}

TEST(loop_detector, reset_releases_references_and_clears_cooldown) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);

    const data::bow_vector bv = make_bow_vec({std::make_pair(1u, 1.0)});
    Mat44_t pose = Mat44_t::Identity();
    auto kf_prev = make_dummy_keyframe(10u, pose, &camera, &orb_params, bv);
    auto kf_query = make_dummy_keyframe(20u, pose, &camera, &orb_params, bv);
    bow_db.add_keyframe(kf_prev);

    YAML::Node cfg;
    cfg["enabled"] = true;
    cfg["min_continuity"] = 0;
    cfg["num_common_words_thr_ratio"] = 0.5f;

    module::loop_detector detector(&bow_db, &bow_vocab, cfg, false);

    // Near UINT_MAX must NOT overflow and bypass cooldown
    detector.set_loop_correct_keyframe_id(std::numeric_limits<unsigned int>::max() - 5u);
    detector.set_current_keyframe(kf_query);
    EXPECT_FALSE(detector.detect_loop_candidates());

    // After reset(), cooldown is cleared and cached current keyframe reference is released.
    // Note: detect_loop_candidates() registers kf_query in bow_db, so erase it from bow_db first
    // to isolate the reference held by loop_detector.
    std::weak_ptr<data::keyframe> weak_query = kf_query;
    bow_db.erase_keyframe(kf_query);
    kf_query.reset();
    EXPECT_FALSE(weak_query.expired());
    detector.reset();
    EXPECT_TRUE(weak_query.expired());

    auto kf_after_reset = make_dummy_keyframe(25u, pose, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_after_reset);
    EXPECT_TRUE(detector.detect_loop_candidates());
}

TEST(loop_detector, configurable_cooldown_enforces_min_loop_interval) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);

    const data::bow_vector bv = make_bow_vec({std::make_pair(1u, 1.0)});
    Mat44_t pose = Mat44_t::Identity();
    auto kf_prev = make_dummy_keyframe(5u, pose, &camera, &orb_params, bv);
    bow_db.add_keyframe(kf_prev);

    YAML::Node cfg;
    cfg["enabled"] = true;
    cfg["min_continuity"] = 0;
    cfg["min_loop_interval_kfs"] = 50;
    cfg["num_common_words_thr_ratio"] = 0.5f;

    module::loop_detector detector(&bow_db, &bow_vocab, cfg, false);

    // Startup guard uses hardcoded 10 KFs before any loop correction
    auto kf_9 = make_dummy_keyframe(9u, pose, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_9);
    EXPECT_FALSE(detector.detect_loop_candidates());
    bow_db.erase_keyframe(kf_9);

    auto kf_10 = make_dummy_keyframe(10u, pose, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_10);
    EXPECT_TRUE(detector.detect_loop_candidates());
    bow_db.erase_keyframe(kf_10);

    // After a loop correction at KF 20, min_loop_interval_kfs=50 blocks KF 69 and allows KF 70
    detector.set_loop_correct_keyframe_id(20u);

    auto kf_69 = make_dummy_keyframe(69u, pose, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_69);
    EXPECT_FALSE(detector.detect_loop_candidates());
    bow_db.erase_keyframe(kf_69);

    auto kf_70 = make_dummy_keyframe(70u, pose, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_70);
    EXPECT_TRUE(detector.detect_loop_candidates());
    bow_db.erase_keyframe(kf_70);

    // reset() restores startup state (10-KF guard from 0)
    detector.reset();
    auto kf_15 = make_dummy_keyframe(15u, pose, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_15);
    EXPECT_TRUE(detector.detect_loop_candidates());
}

TEST(loop_detector, scale_bounds_gate_rejects_out_of_range_and_accepts_in_range) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);

    const data::bow_vector bv = make_bow_vec({std::make_pair(1u, 1.0)});
    unsigned int next_lm_id = 0u;
    auto kf_cand = make_sphere_keyframe(10u, Vec3_t::Zero(), 5.0, next_lm_id, &camera, &orb_params, bv);
    bow_db.add_keyframe(kf_cand);

    YAML::Node cfg;
    cfg["enabled"] = true;
    cfg["min_continuity"] = 0;
    cfg["min_scale_ratio"] = 0.5;
    cfg["max_scale_ratio"] = 2.0;
    cfg["num_common_words_thr_ratio"] = 0.5f;

    module::loop_detector detector(&bow_db, &bow_vocab, cfg, false);

    // Query with 3.0x landmark scale must be rejected by max_scale_ratio=2.0
    auto kf_bad_scale = make_sphere_keyframe(20u, Vec3_t::Zero(), 15.0, next_lm_id, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_bad_scale);
    ASSERT_TRUE(detector.detect_loop_candidates());
    EXPECT_FALSE(detector.validate_candidates());
    bow_db.erase_keyframe(kf_bad_scale);

    // Query with 1.0x landmark scale must be accepted
    auto kf_ok_scale = make_sphere_keyframe(21u, Vec3_t::Zero(), 5.0, next_lm_id, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_ok_scale);
    ASSERT_TRUE(detector.detect_loop_candidates());
    EXPECT_TRUE(detector.validate_candidates());
}

TEST(loop_detector, temporal_sim3_consistency_requires_consistent_detections_and_bypasses_manual) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db(&bow_vocab);

    const data::bow_vector bv = make_bow_vec({std::make_pair(1u, 1.0)});
    const data::bow_vector no_match_bv = make_bow_vec({std::make_pair(999u, 1.0)});
    unsigned int next_lm_id = 0u;
    auto kf_cand = make_sphere_keyframe(10u, Vec3_t::Zero(), 5.0, next_lm_id, &camera, &orb_params, bv);
    bow_db.add_keyframe(kf_cand);

    YAML::Node cfg;
    cfg["enabled"] = true;
    cfg["min_continuity"] = 0;
    cfg["min_consistent_sim3_kfs"] = 2;
    cfg["sim3_consistency_window_kfs"] = 3;
    cfg["sim3_consistency_max_pos_diff"] = 1.5;
    cfg["num_common_words_thr_ratio"] = 0.5f;

    module::loop_detector detector(&bow_db, &bow_vocab, cfg, false);

    // 1st detection (dx = 0.0): buffered, requires 2 consistent detections
    auto kf_1 = make_sphere_keyframe(20u, Vec3_t(0.0, 0.0, 0.0), 5.0, next_lm_id, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_1);
    ASSERT_TRUE(detector.detect_loop_candidates());
    EXPECT_FALSE(detector.validate_candidates());
    bow_db.erase_keyframe(kf_1);

    // 2nd detection with inconsistent drift (dx = 5.0 > 1.5): rejected (1/2)
    auto kf_2 = make_sphere_keyframe(21u, Vec3_t(5.0, 0.0, 0.0), 5.0, next_lm_id, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_2);
    ASSERT_TRUE(detector.detect_loop_candidates());
    EXPECT_FALSE(detector.validate_candidates());
    bow_db.erase_keyframe(kf_2);

    // 3rd detection consistent with 2nd (dx = 5.2, diff = 0.2 <= 1.5): accepted (2/2)
    auto kf_3 = make_sphere_keyframe(22u, Vec3_t(5.2, 0.0, 0.0), 5.0, next_lm_id, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_3);
    ASSERT_TRUE(detector.detect_loop_candidates());
    EXPECT_TRUE(detector.validate_candidates());
    bow_db.erase_keyframe(kf_3);

    // set_loop_correct_keyframe_id() clears consistency history
    detector.set_loop_correct_keyframe_id(50u);
    auto kf_4 = make_sphere_keyframe(60u, Vec3_t(5.2, 0.0, 0.0), 5.0, next_lm_id, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_4);
    ASSERT_TRUE(detector.detect_loop_candidates());
    EXPECT_FALSE(detector.validate_candidates());
    bow_db.erase_keyframe(kf_4);

    // Advance sequence counter past sim3_consistency_window_kfs=3 so kf_4 record expires
    Mat44_t pose = Mat44_t::Identity();
    for (unsigned int i = 0; i < 3; ++i) {
        auto kf_gap = make_dummy_keyframe(61u + i, pose, &camera, &orb_params, no_match_bv);
        detector.set_current_keyframe(kf_gap);
        EXPECT_FALSE(detector.detect_loop_candidates());
        bow_db.erase_keyframe(kf_gap);
    }

    // Detection consistent with expired kf_4 must start fresh (1/2 -> false)
    auto kf_5 = make_sphere_keyframe(64u, Vec3_t(5.2, 0.0, 0.0), 5.0, next_lm_id, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_5);
    ASSERT_TRUE(detector.detect_loop_candidates());
    EXPECT_FALSE(detector.validate_candidates());
    bow_db.erase_keyframe(kf_5);

    // Manual add_loop_candidate() bypasses temporal consistency check
    auto kf_manual = make_sphere_keyframe(65u, Vec3_t(0.0, 0.0, 0.0), 5.0, next_lm_id, &camera, &orb_params, bv);
    detector.set_current_keyframe(kf_manual);
    detector.add_loop_candidate(kf_cand);
    EXPECT_TRUE(detector.validate_candidates());
}
