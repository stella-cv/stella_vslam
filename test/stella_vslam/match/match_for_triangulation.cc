#include "stella_vslam/camera/equirectangular.h"
#include "stella_vslam/data/bow_vocabulary.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/feature/orb_params.h"
#include "stella_vslam/match/bow_tree.h"
#include "stella_vslam/match/robust.h"
#include "stella_vslam/solve/essential_solver.h"

#include <gtest/gtest.h>

using namespace stella_vslam;

namespace {

cv::Mat make_binary_descriptor(unsigned int num_set_bits) {
    cv::Mat desc = cv::Mat::zeros(1, 32, CV_8U);
    unsigned int remaining = num_set_bits;
    for (int col = 0; col < 32 && remaining > 0; ++col) {
        uint8_t byte = 0;
        for (int bit = 0; bit < 8 && remaining > 0; ++bit) {
            byte |= static_cast<uint8_t>(1u << bit);
            --remaining;
        }
        desc.at<uint8_t>(0, col) = byte;
    }
    return desc;
}

std::shared_ptr<data::keyframe> make_test_keyframe(
    unsigned int id,
    const Mat44_t& pose_cw,
    camera::base* camera,
    const feature::orb_params* orb_params,
    const std::vector<unsigned int>& desc_set_bits,
    const std::vector<Vec3_t>& bearings) {
    cv::Mat descs(static_cast<int>(desc_set_bits.size()), 32, CV_8U);
    std::vector<cv::KeyPoint> kps;
    eigen_alloc_vector<Vec3_t> bearing_vec;
    std::vector<float> stereo_x_right(desc_set_bits.size(), -1.0f);
    std::vector<float> depths(desc_set_bits.size(), -1.0f);
    data::bow_vector bow_vec;
    data::bow_feature_vector bow_feat_vec;

    for (size_t i = 0; i < desc_set_bits.size(); ++i) {
        make_binary_descriptor(desc_set_bits[i]).copyTo(descs.row(static_cast<int>(i)));
        const cv::Point2f pt = camera->convert_bearing_to_point(bearings[i]);
        kps.emplace_back(pt, 31.0f, 0.0f, 1.0f, 0);
        bearing_vec.push_back(bearings[i]);
        bow_feat_vec[0].push_back(static_cast<unsigned int>(i));
    }

    data::frame_observation obs(descs, kps, bearing_vec, stereo_x_right, depths);
    return data::keyframe::make_keyframe(id, static_cast<double>(id), pose_cw, camera, orb_params, obs, bow_vec, bow_feat_vec);
}

struct triangulation_match_fixture {
    camera::equirectangular camera{"test_eq", camera::color_order_t::RGB, 1920, 960, 30.0};
    feature::orb_params orb_params{"test_orb", 1.2f, 1, 20, 7};
    Mat44_t pose_1w = Mat44_t::Identity();
    Mat44_t pose_2w = Mat44_t::Identity();
    Mat33_t E_12 = Mat33_t::Zero();
    Vec3_t bearing_1 = Vec3_t::Zero();
    Vec3_t bearing_2 = Vec3_t::Zero();

    triangulation_match_fixture() {
        // Camera 1 at (0, 0, 0), Camera 2 at (1, 0, 0); 3D point at (0.5, 0, 5.0)
        pose_2w.block<3, 1>(0, 3) = Vec3_t(-1.0, 0.0, 0.0);
        E_12 = solve::essential_solver::create_E_21(
            pose_2w.block<3, 3>(0, 0), pose_2w.block<3, 1>(0, 3),
            pose_1w.block<3, 3>(0, 0), pose_1w.block<3, 1>(0, 3));
        const Vec3_t pt_w(0.5, 0.0, 5.0);
        bearing_1 = pt_w.normalized();
        bearing_2 = (pt_w - Vec3_t(1.0, 0.0, 0.0)).normalized();
    }

    template<typename Matcher>
    std::vector<std::pair<unsigned int, unsigned int>> run(const std::vector<unsigned int>& kf2_dists,
                                                           unsigned int low_thr = 50,
                                                           float lowe_ratio = 0.95f) {
        auto kf1 = make_test_keyframe(0, pose_1w, &camera, &orb_params, {0}, {bearing_1});
        std::vector<Vec3_t> kf2_bearings(kf2_dists.size(), bearing_2);
        auto kf2 = make_test_keyframe(1, pose_2w, &camera, &orb_params, kf2_dists, kf2_bearings);

        Matcher matcher(lowe_ratio, false, match::distance_thresholds(low_thr, low_thr * 2));
        std::vector<std::pair<unsigned int, unsigned int>> matches;
        matcher.match_for_triangulation(kf1, kf2, E_12, matches, 0.01f);
        return matches;
    }
};

} // namespace

TEST(match_for_triangulation, solo_candidate_at_and_near_low_threshold) {
    triangulation_match_fixture fx;

    // Previously rejected because best_hamm_dist was initialized to dist_thrs_.low (50),
    // which polluted second_best_hamm_dist with 50 and caused 0.95 * 50 = 47.5 < 49 (and 50 < 50 false).
    for (unsigned int d : {48u, 49u, 50u}) {
        const auto bow_matches = fx.run<match::bow_tree>({d}, 50, 0.95f);
        ASSERT_EQ(bow_matches.size(), 1u) << "bow_tree failed for solo dist=" << d;
        EXPECT_EQ(bow_matches[0].first, 0u);
        EXPECT_EQ(bow_matches[0].second, 0u);

        const auto robust_matches = fx.run<match::robust>({d}, 50, 0.95f);
        ASSERT_EQ(robust_matches.size(), 1u) << "robust failed for solo dist=" << d;
        EXPECT_EQ(robust_matches[0].first, 0u);
        EXPECT_EQ(robust_matches[0].second, 0u);
    }

    // Strictly above low threshold must still be rejected
    EXPECT_TRUE(fx.run<match::bow_tree>({51u}, 50, 0.95f).empty());
    EXPECT_TRUE(fx.run<match::robust>({51u}, 50, 0.95f).empty());
}

TEST(match_for_triangulation, ambiguous_pair_rejected_regardless_of_candidate_order) {
    triangulation_match_fixture fx;

    // Ratio 40 / 41 = 0.9756 > 0.95 -> must be rejected in BOTH orders.
    // Previously (40, 41) was falsely accepted because `if (best_hamm_dist < hamm_dist) continue;`
    // skipped the second-best candidate (41) before updating second_best_hamm_dist.
    EXPECT_TRUE(fx.run<match::bow_tree>({40u, 41u}, 50, 0.95f).empty());
    EXPECT_TRUE(fx.run<match::bow_tree>({41u, 40u}, 50, 0.95f).empty());
    EXPECT_TRUE(fx.run<match::robust>({40u, 41u}, 50, 0.95f).empty());
    EXPECT_TRUE(fx.run<match::robust>({41u, 40u}, 50, 0.95f).empty());

    // Equal-distance tie must also be rejected
    EXPECT_TRUE(fx.run<match::bow_tree>({30u, 30u}, 50, 0.95f).empty());
    EXPECT_TRUE(fx.run<match::robust>({30u, 30u}, 50, 0.95f).empty());
}

TEST(match_for_triangulation, unambiguous_pair_accepted_regardless_of_candidate_order) {
    triangulation_match_fixture fx;

    // Ratio 20 / 40 = 0.50 <= 0.95 -> must accept the closer candidate in both orders
    const auto bow_ab = fx.run<match::bow_tree>({20u, 40u}, 50, 0.95f);
    ASSERT_EQ(bow_ab.size(), 1u);
    EXPECT_EQ(bow_ab[0].second, 0u);

    const auto bow_ba = fx.run<match::bow_tree>({40u, 20u}, 50, 0.95f);
    ASSERT_EQ(bow_ba.size(), 1u);
    EXPECT_EQ(bow_ba[0].second, 1u);

    const auto robust_ab = fx.run<match::robust>({20u, 40u}, 50, 0.95f);
    ASSERT_EQ(robust_ab.size(), 1u);
    EXPECT_EQ(robust_ab[0].second, 0u);

    const auto robust_ba = fx.run<match::robust>({40u, 20u}, 50, 0.95f);
    ASSERT_EQ(robust_ba.size(), 1u);
    EXPECT_EQ(robust_ba[0].second, 1u);
}
