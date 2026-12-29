#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/feature/orb_params.h"
#include "stella_vslam/match/scale_distance_filter.h"

#include <gtest/gtest.h>

using namespace stella_vslam;

TEST(scale_distance_filter, load_yaml_defaults_custom_and_fallback) {
    {
        const auto filter = match::scale_distance_filter::from_yaml(YAML::Node());
        EXPECT_TRUE(filter.is_enabled());
        EXPECT_FLOAT_EQ(filter.margin_far(), 1.3f);
        EXPECT_FLOAT_EQ(filter.margin_near(), 1.0f / 1.3f);
    }
    {
        const auto node = YAML::Load(
            "System:\n"
            "  enable_scale_distance_filter: false\n"
            "  dist_margin_far: 3.0\n")["System"];
        const auto filter = match::scale_distance_filter::from_yaml(node);
        EXPECT_FALSE(filter.is_enabled());
        EXPECT_FLOAT_EQ(filter.margin_far(), 3.0f);
        EXPECT_FLOAT_EQ(filter.margin_near(), 1.0f / 3.0f);
    }
    {
        const auto node = YAML::Load(
            "System:\n"
            "  dist_margin_far: 2.0\n"
            "  dist_margin_near: 0.4\n")["System"];
        const auto filter = match::scale_distance_filter::from_yaml(node);
        EXPECT_TRUE(filter.is_enabled());
        EXPECT_FLOAT_EQ(filter.margin_far(), 2.0f);
        EXPECT_FLOAT_EQ(filter.margin_near(), 0.4f);
    }
    {
        const auto node = YAML::Load(
            "System:\n"
            "  dist_margin_far: 0.0\n"
            "  dist_margin_near: -0.5\n")["System"];
        const auto filter = match::scale_distance_filter::from_yaml(node);
        EXPECT_FLOAT_EQ(filter.margin_far(), 1.3f);
        EXPECT_FLOAT_EQ(filter.margin_near(), 1.0f / 1.3f);
    }
}

TEST(scale_distance_filter, check_landmark_distance) {
    feature::orb_params orb_params("single_level", 1.2f, 1, 20, 7);
    data::frame_observation frm_obs;
    frm_obs.undist_keypts_.emplace_back(0.0f, 0.0f, 31.0f, 0.0f, 1.0f, 0);
    data::bow_vector bow_vec;
    data::bow_feature_vector bow_feat_vec;

    auto keyfrm = data::keyframe::make_keyframe(
        0, 0.0, Mat44_t::Identity(), nullptr, &orb_params, frm_obs, bow_vec, bow_feat_vec);
    auto lm = std::make_shared<data::landmark>(0, Vec3_t(0.0, 0.0, 10.0), keyfrm);
    lm->add_observation(keyfrm, 0);
    lm->update_mean_normal_and_obs_scale_variance();

    // For single-level pyramid at distance 10.0, min_valid_dist == max_valid_dist == 10.0.
    const match::scale_distance_filter filter(true, 2.0f, 0.5f);
    EXPECT_EQ(filter.check(*lm, 10.0f), match::scale_distance_filter::result::ok);
    EXPECT_TRUE(filter.is_inside(*lm, 10.0f));
    EXPECT_EQ(filter.check(*lm, 4.9f), match::scale_distance_filter::result::too_near);
    EXPECT_FALSE(filter.is_inside(*lm, 4.9f));
    EXPECT_EQ(filter.check(*lm, 20.1f), match::scale_distance_filter::result::too_far);
    EXPECT_FALSE(filter.is_inside(*lm, 20.1f));

    const match::scale_distance_filter disabled_filter(false, 2.0f, 0.5f);
    EXPECT_EQ(disabled_filter.check(*lm, 0.1f), match::scale_distance_filter::result::ok);
    EXPECT_EQ(disabled_filter.check(*lm, 1000.0f), match::scale_distance_filter::result::ok);
}
