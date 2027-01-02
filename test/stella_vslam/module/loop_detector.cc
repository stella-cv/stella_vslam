#include "stella_vslam/camera/equirectangular.h"
#include "stella_vslam/data/bow_database.h"
#include "stella_vslam/data/bow_vocabulary.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/feature/orb_params.h"
#include "stella_vslam/module/loop_detector.h"

#include <gtest/gtest.h>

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
