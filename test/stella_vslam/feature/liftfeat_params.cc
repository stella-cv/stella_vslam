#include "stella_vslam/feature/orb_extractor.h"
#include "stella_vslam/feature/orb_params.h"

#include <numeric>

#include <gtest/gtest.h>

using namespace stella_vslam;

TEST(liftfeat_params, load_yaml_defaults_custom_and_fallback) {
    {
        const auto params = feature::liftfeat_params::from_yaml(YAML::Node());
        EXPECT_EQ(params.model_path_, "liftfeat_core.onnx");
        EXPECT_EQ(params.nms_radius_, 0);
        EXPECT_FLOAT_EQ(params.conf_thresh_, 0.015f);
        EXPECT_EQ(params.max_keypoints_, 4096);
        EXPECT_FALSE(params.allocate_by_level_);
    }
    {
        const auto node = YAML::Load(
            "Preprocessing:\n"
            "  onnx_model_path: \"/tmp/custom.onnx\"\n"
            "  liftfeat_nms_radius: 2\n"
            "  liftfeat_conf_thresh: 0.06\n"
            "  liftfeat_max_keypoints: 2000\n"
            "  liftfeat_allocate_by_level: true\n")["Preprocessing"];
        const auto params = feature::liftfeat_params::from_yaml(node);
        EXPECT_EQ(params.model_path_, "/tmp/custom.onnx");
        EXPECT_EQ(params.nms_radius_, 2);
        EXPECT_FLOAT_EQ(params.conf_thresh_, 0.06f);
        EXPECT_EQ(params.max_keypoints_, 2000);
        EXPECT_TRUE(params.allocate_by_level_);
    }
    {
        const auto node = YAML::Load(
            "Preprocessing:\n"
            "  liftfeat_nms_radius: -1\n"
            "  liftfeat_conf_thresh: -0.01\n"
            "  liftfeat_max_keypoints: 0\n")["Preprocessing"];
        const auto params = feature::liftfeat_params::from_yaml(node);
        EXPECT_EQ(params.nms_radius_, 0);
        EXPECT_FLOAT_EQ(params.conf_thresh_, 0.015f);
        EXPECT_EQ(params.max_keypoints_, 4096);
    }
}

TEST(liftfeat_params, level_quota_allocation) {
    {
        const feature::orb_params params("l4", 1.2f, 4, 20, 7);
        const auto quotas = feature::orb_extractor::compute_liftfeat_level_quotas(&params, 4096, false);
        ASSERT_EQ(quotas.size(), 4u);
        for (int q : quotas) {
            EXPECT_EQ(q, 4096);
        }
    }
    {
        const feature::orb_params params("l1", 1.2f, 1, 20, 7);
        const auto quotas = feature::orb_extractor::compute_liftfeat_level_quotas(&params, 4096, true);
        ASSERT_EQ(quotas.size(), 1u);
        EXPECT_EQ(quotas[0], 4096);
    }
    {
        const feature::orb_params params("l4_alloc", 1.2f, 4, 20, 7);
        const auto quotas = feature::orb_extractor::compute_liftfeat_level_quotas(&params, 4096, true);
        ASSERT_EQ(quotas.size(), 4u);
        EXPECT_EQ(std::accumulate(quotas.begin(), quotas.end(), 0), 4096);
        EXPECT_GT(quotas[0], quotas[1]);
        EXPECT_GT(quotas[1], quotas[2]);
        EXPECT_GT(quotas[2], quotas[3]);
        EXPECT_GT(quotas[3], 0);
    }
    {
        const feature::orb_params params("l4_tiny", 1.2f, 4, 20, 7);
        const auto quotas = feature::orb_extractor::compute_liftfeat_level_quotas(&params, 2, true);
        ASSERT_EQ(quotas.size(), 4u);
        EXPECT_EQ(std::accumulate(quotas.begin(), quotas.end(), 0), 2);
        EXPECT_EQ(quotas[0], 2);
        EXPECT_EQ(quotas[1], 0);
        EXPECT_EQ(quotas[2], 0);
        EXPECT_EQ(quotas[3], 0);
    }
}
