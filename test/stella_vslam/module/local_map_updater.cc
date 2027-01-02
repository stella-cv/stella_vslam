#include "stella_vslam/camera/equirectangular.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/feature/orb_params.h"
#include "stella_vslam/module/local_map_updater.h"

#include <gtest/gtest.h>

#include <memory>
#include <unordered_set>
#include <vector>

using namespace stella_vslam;

namespace {

std::shared_ptr<data::keyframe> make_dummy_keyframe(unsigned int id,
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
    Mat44_t pose_cw = Mat44_t::Identity();
    return data::keyframe::make_keyframe(id, static_cast<double>(id), pose_cw, camera, orb_params, obs, bow_vec, bow_feat_vec);
}

} // namespace

TEST(local_map_updater, retains_fixed_kfs_alongside_temporal_kfs_without_double_counting) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);

    constexpr unsigned int fixed_thr = 100u;
    constexpr unsigned int max_fixed = 4u;

    std::vector<std::shared_ptr<data::keyframe>> kfs;
    // 4 fixed KFs (id 0..3) and 3 temporal KFs (id 100..102)
    const std::vector<unsigned int> ids = {0u, 1u, 2u, 3u, 100u, 101u, 102u};
    for (unsigned int id : ids) {
        kfs.push_back(make_dummy_keyframe(id, 10u, &camera, &orb_params));
    }

    // Create 10 landmarks shared by the frame; temporal KFs observe more LMs so they rank first
    std::vector<std::shared_ptr<data::landmark>> frm_lms;
    for (unsigned int i = 0; i < 10u; ++i) {
        auto lm = std::make_shared<data::landmark>(i, Vec3_t(0.0, 0.0, 10.0), kfs[0]);
        for (size_t k = 0; k < kfs.size(); ++k) {
            const unsigned int id = ids[k];
            const bool observe = (id >= fixed_thr) ? (i < 9u) : (i < 4u);
            if (observe) {
                lm->connect_to_keyframe(kfs[k], i);
            }
        }
        frm_lms.push_back(lm);
    }

    module::local_map_updater updater(max_fixed);
    unsigned int num_temporal = 0u;
    ASSERT_TRUE(updater.acquire_local_map(frm_lms, fixed_thr, num_temporal));

    const auto local_kfs = updater.get_local_keyframes();
    EXPECT_EQ(num_temporal, 3u);
    EXPECT_EQ(local_kfs.size(), 7u);

    std::unordered_set<unsigned int> got_ids;
    for (const auto& kf : local_kfs) {
        got_ids.insert(kf->id_);
    }
    for (unsigned int id : ids) {
        EXPECT_TRUE(got_ids.count(id) == 1u) << "missing keyframe id " << id;
    }
}

TEST(local_map_updater, duplicate_second_order_temporal_kf_counted_once) {
    camera::equirectangular camera("test_eq", camera::color_order_t::RGB, 1920, 960, 30.0);
    feature::orb_params orb_params("test_orb", 1.2f, 1, 20, 7);

    constexpr unsigned int fixed_thr = 100u;
    constexpr unsigned int max_fixed = 4u;

    auto kf_f0 = make_dummy_keyframe(0u, 5u, &camera, &orb_params);
    auto kf_f1 = make_dummy_keyframe(1u, 5u, &camera, &orb_params);
    auto kf_t0 = make_dummy_keyframe(100u, 5u, &camera, &orb_params);
    auto kf_t1 = make_dummy_keyframe(101u, 5u, &camera, &orb_params);

    // Connect both fixed KFs to the same temporal second-order KFs
    kf_f0->graph_node_->add_connection(kf_t0, 20u);
    kf_t0->graph_node_->add_connection(kf_f0, 20u);
    kf_f1->graph_node_->add_connection(kf_t0, 20u);
    kf_t0->graph_node_->add_connection(kf_f1, 20u);

    kf_f0->graph_node_->add_connection(kf_t1, 15u);
    kf_t1->graph_node_->add_connection(kf_f0, 15u);
    kf_f1->graph_node_->add_connection(kf_t1, 15u);
    kf_t1->graph_node_->add_connection(kf_f1, 15u);

    auto lm = std::make_shared<data::landmark>(0u, Vec3_t(0.0, 0.0, 10.0), kf_f0);
    lm->connect_to_keyframe(kf_f0, 0u);
    lm->connect_to_keyframe(kf_f1, 0u);
    std::vector<std::shared_ptr<data::landmark>> frm_lms = {lm};

    module::local_map_updater updater(max_fixed);
    unsigned int num_temporal = 0u;
    ASSERT_TRUE(updater.acquire_local_map(frm_lms, fixed_thr, num_temporal));

    EXPECT_EQ(num_temporal, 2u);
    EXPECT_EQ(updater.get_local_keyframes().size(), 4u);
}
