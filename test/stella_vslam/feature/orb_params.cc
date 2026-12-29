#include "stella_vslam/feature/orb_params.h"

#include <cmath>

#include <gtest/gtest.h>

using namespace stella_vslam;

TEST(orb_params, load_yaml_without_rectangle_mask) {
    const std::string yaml =
        "Feature:\n"
        "  name: \"ORB setting for test\"\n"
        "  scale_factor: 1.3\n"
        "  num_levels: 12\n"
        "  ini_fast_threshold: 25\n"
        "  min_fast_threshold: 9\n";

    const auto yaml_node = YAML::Load(yaml);
    const auto params = feature::orb_params(yaml_node["Feature"]);

    EXPECT_FLOAT_EQ(params.scale_factor_, 1.3);
    EXPECT_EQ(params.num_levels_, 12);
    EXPECT_EQ(params.ini_fast_thr_, 25);
    EXPECT_EQ(params.min_fast_thr_, 9);
}

TEST(orb_params, calc_scale_factors) {
    const unsigned int num_scale_levels = 10;
    const float scale_factor = 1.26;

    const auto scale_factors = feature::orb_params::calc_scale_factors(num_scale_levels, scale_factor);

    for (unsigned int level = 0; level < num_scale_levels; ++level) {
        EXPECT_FLOAT_EQ(scale_factors.at(level), std::pow(scale_factor, level));
    }
}

TEST(orb_params, calc_inv_scale_factors) {
    const unsigned int num_scale_levels = 10;
    const float scale_factor = 1.26;

    const auto inv_scale_factors = feature::orb_params::calc_inv_scale_factors(num_scale_levels, scale_factor);

    for (unsigned int level = 0; level < num_scale_levels; ++level) {
        EXPECT_FLOAT_EQ(inv_scale_factors.at(level), std::pow((1.0f / scale_factor), level));
    }
}

TEST(orb_params, calc_level_sigma_sq) {
    const unsigned int num_scale_levels = 10;
    const float scale_factor = 1.26;

    const auto level_sigma_sq = feature::orb_params::calc_level_sigma_sq(num_scale_levels, scale_factor);
    float scale_factor_at_level = 1.0;
    for (unsigned int level = 0; level < num_scale_levels; ++level) {
        EXPECT_FLOAT_EQ(level_sigma_sq.at(level), scale_factor_at_level * scale_factor_at_level);
        scale_factor_at_level = scale_factor * scale_factor_at_level;
    }
}

TEST(orb_params, calc_inv_level_sigma_sq) {
    const unsigned int num_scale_levels = 10;
    const float scale_factor = 1.26;

    const auto inv_level_sigma_sq = feature::orb_params::calc_inv_level_sigma_sq(num_scale_levels, scale_factor);
    float scale_factor_at_level = 1.0;
    for (unsigned int level = 0; level < num_scale_levels; ++level) {
        EXPECT_FLOAT_EQ(inv_level_sigma_sq.at(level), 1.0f / (scale_factor_at_level * scale_factor_at_level));
        scale_factor_at_level = scale_factor * scale_factor_at_level;
    }
}

TEST(orb_params, invalid_base_values_fall_back_safely) {
    const feature::orb_params p_zero_levels("zero_levels", 1.2f, 0, 20, 7);
    EXPECT_EQ(p_zero_levels.num_levels_, 1u);
    EXPECT_EQ(p_zero_levels.scale_factors_.size(), 1u);

    const feature::orb_params p_zero_sf("zero_sf", 0.0f, 1, 20, 7);
    EXPECT_FLOAT_EQ(p_zero_sf.scale_factor_, 1.2f);
    EXPECT_TRUE(std::isfinite(p_zero_sf.log_scale_factor_));

    const feature::orb_params p_neg_sf("neg_sf", -1.2f, 1, 20, 7);
    EXPECT_FLOAT_EQ(p_neg_sf.scale_factor_, 1.2f);
}
