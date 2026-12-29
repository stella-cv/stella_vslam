#include "stella_vslam/feature/clidd_extractor.h"

#include <gtest/gtest.h>

using namespace stella_vslam;

TEST(clidd_params, descriptor_type_conversion) {
    EXPECT_EQ(feature::descriptor_type_from_string("CLIDD"), feature::descriptor_type::CLIDD);
    EXPECT_EQ(feature::descriptor_type_from_string("clidd"), feature::descriptor_type::CLIDD);
    EXPECT_EQ(feature::descriptor_type_to_string(feature::descriptor_type::CLIDD), "CLIDD");
}

TEST(clidd_params, load_yaml_defaults_custom_and_fallback) {
    {
        const auto params = feature::clidd_params::from_yaml(YAML::Node());
        EXPECT_EQ(params.model_path_, "clidd_l64_fp16.onnx");
        EXPECT_FLOAT_EQ(params.score_thresh_, -5.0f);
        EXPECT_EQ(params.max_keypoints_, 1024);
        EXPECT_FALSE(params.allocate_by_level_);
    }
    {
        const auto node = YAML::Load(
            "Preprocessing:\n"
            "  onnx_model_path: \"/tmp/clidd.onnx\"\n"
            "  clidd_score_thresh: -2.5\n"
            "  clidd_max_keypoints: 2048\n"
            "  clidd_allocate_by_level: true\n")["Preprocessing"];
        const auto params = feature::clidd_params::from_yaml(node);
        EXPECT_EQ(params.model_path_, "/tmp/clidd.onnx");
        EXPECT_FLOAT_EQ(params.score_thresh_, -2.5f);
        EXPECT_EQ(params.max_keypoints_, 2048);
        EXPECT_TRUE(params.allocate_by_level_);
    }
    {
        const auto node = YAML::Load(
            "Preprocessing:\n"
            "  clidd_score_thresh: .nan\n"
            "  clidd_max_keypoints: 0\n")["Preprocessing"];
        const auto params = feature::clidd_params::from_yaml(node);
        EXPECT_FLOAT_EQ(params.score_thresh_, -5.0f);
        EXPECT_EQ(params.max_keypoints_, 1024);
    }
    {
        const auto node = YAML::Load(
            "Preprocessing:\n"
            "  clidd_score_thresh: .inf\n"
            "  clidd_max_keypoints: -10\n")["Preprocessing"];
        const auto params = feature::clidd_params::from_yaml(node);
        EXPECT_FLOAT_EQ(params.score_thresh_, -5.0f);
        EXPECT_EQ(params.max_keypoints_, 1024);
    }
    {
        const auto non_map = YAML::Load("- item1\n- item2\n");
        const auto params = feature::clidd_params::from_yaml(non_map);
        EXPECT_EQ(params.model_path_, "clidd_l64_fp16.onnx");
        EXPECT_FLOAT_EQ(params.score_thresh_, -5.0f);
        EXPECT_EQ(params.max_keypoints_, 1024);
    }
}
