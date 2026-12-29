#include "stella_vslam/data/common.h"

#include <cstring>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

using namespace stella_vslam;

TEST(common_descriptors, legacy_binary_32_roundtrip) {
    cv::Mat src(5, 32, CV_8U);
    for (int r = 0; r < src.rows; ++r) {
        for (int c = 0; c < src.cols; ++c) {
            src.at<uint8_t>(r, c) = static_cast<uint8_t>((r * 37 + c * 13) & 0xFF);
        }
    }

    const auto j = data::convert_descriptors_to_json(src);
    ASSERT_TRUE(j.is_array());
    ASSERT_EQ(j.size(), 5u);

    // Round-trip through MessagePack binary encoding
    const auto msgpack = nlohmann::json::to_msgpack(j);
    const auto j_loaded = nlohmann::json::from_msgpack(msgpack);
    const cv::Mat dst = data::convert_json_to_descriptors(j_loaded);

    ASSERT_EQ(dst.type(), CV_8U);
    ASSERT_EQ(dst.rows, src.rows);
    ASSERT_EQ(dst.cols, src.cols);
    EXPECT_EQ(std::memcmp(src.data, dst.data, src.total() * src.elemSize()), 0);
}

TEST(common_descriptors, float32_64_roundtrip_bit_exact) {
    cv::Mat src(7, 64, CV_32F);
    for (int r = 0; r < src.rows; ++r) {
        for (int c = 0; c < src.cols; ++c) {
            src.at<float>(r, c) = static_cast<float>(r - 3) * 0.125f - static_cast<float>(c) * 0.03125f;
        }
    }
    src.at<float>(0, 0) = -0.0f;
    src.at<float>(0, 1) = 0.0f;

    const auto j = data::convert_descriptors_to_json(src);
    ASSERT_TRUE(j.is_object());
    EXPECT_EQ(j.at("type").get<int>(), CV_32F);
    EXPECT_EQ(j.at("cols").get<int>(), 64);
    EXPECT_EQ(j.at("rows").get<int>(), 7);

    const auto msgpack = nlohmann::json::to_msgpack(j);
    const auto j_loaded = nlohmann::json::from_msgpack(msgpack);
    const cv::Mat dst = data::convert_json_to_descriptors(j_loaded);

    ASSERT_EQ(dst.type(), CV_32F);
    ASSERT_EQ(dst.rows, src.rows);
    ASSERT_EQ(dst.cols, src.cols);
    EXPECT_EQ(std::memcmp(src.data, dst.data, src.total() * src.elemSize()), 0);
}

TEST(common_descriptors, arbitrary_dimensions_and_non_continuous_roi) {
    for (const int cols : {48, 64, 128}) {
        cv::Mat full(6, cols + 16, CV_32F);
        for (int r = 0; r < full.rows; ++r) {
            for (int c = 0; c < full.cols; ++c) {
                full.at<float>(r, c) = static_cast<float>(r * 100 + c) * 0.01f;
            }
        }
        cv::Mat roi = full(cv::Rect(4, 1, cols, 4));
        ASSERT_FALSE(roi.isContinuous());

        const auto j = data::convert_descriptors_to_json(roi);
        const cv::Mat dst = data::convert_json_to_descriptors(j);

        ASSERT_EQ(dst.type(), CV_32F);
        ASSERT_EQ(dst.rows, roi.rows);
        ASSERT_EQ(dst.cols, roi.cols);
        for (int r = 0; r < roi.rows; ++r) {
            for (int c = 0; c < roi.cols; ++c) {
                EXPECT_FLOAT_EQ(dst.at<float>(r, c), roi.at<float>(r, c));
            }
        }
    }
}

TEST(common_descriptors, unaligned_legacy_and_non32_uint8) {
    // Non-continuous CV_8U 32-col ROI at unaligned column offset
    {
        cv::Mat full(5, 40, CV_8U);
        for (int r = 0; r < full.rows; ++r) {
            for (int c = 0; c < full.cols; ++c) {
                full.at<uint8_t>(r, c) = static_cast<uint8_t>((r * 29 + c * 7) & 0xFF);
            }
        }
        cv::Mat roi = full(cv::Rect(1, 1, 32, 3));
        ASSERT_FALSE(roi.isContinuous());

        const auto j = data::convert_descriptors_to_json(roi);
        ASSERT_TRUE(j.is_array());
        const cv::Mat dst = data::convert_json_to_descriptors(j);
        ASSERT_EQ(dst.type(), CV_8U);
        ASSERT_EQ(dst.rows, 3);
        ASSERT_EQ(dst.cols, 32);
        for (int r = 0; r < roi.rows; ++r) {
            for (int c = 0; c < roi.cols; ++c) {
                EXPECT_EQ(dst.at<uint8_t>(r, c), roi.at<uint8_t>(r, c));
            }
        }
    }
    // Non-32-col CV_8U uses object/base64 format
    for (const int cols : {16, 64}) {
        cv::Mat src(4, cols, CV_8U);
        for (int r = 0; r < src.rows; ++r) {
            for (int c = 0; c < src.cols; ++c) {
                src.at<uint8_t>(r, c) = static_cast<uint8_t>((r * 41 + c * 3) & 0xFF);
            }
        }
        const auto j = data::convert_descriptors_to_json(src);
        ASSERT_TRUE(j.is_object());
        const cv::Mat dst = data::convert_json_to_descriptors(j);
        ASSERT_EQ(dst.type(), CV_8U);
        ASSERT_EQ(dst.rows, src.rows);
        ASSERT_EQ(dst.cols, cols);
        EXPECT_EQ(std::memcmp(src.data, dst.data, src.total() * src.elemSize()), 0);
    }
}

TEST(common_descriptors, empty_and_invalid_inputs) {
    {
        cv::Mat default_empty;
        const auto j = data::convert_descriptors_to_json(default_empty);
        ASSERT_TRUE(j.is_array());
        const cv::Mat dst = data::convert_json_to_descriptors(j);
        EXPECT_EQ(dst.rows, 0);
        EXPECT_EQ(dst.type(), CV_8U);
    }
    {
        cv::Mat empty_bin(0, 32, CV_8U);
        const auto j = data::convert_descriptors_to_json(empty_bin);
        const cv::Mat dst = data::convert_json_to_descriptors(j);
        EXPECT_EQ(dst.rows, 0);
        EXPECT_EQ(dst.cols, 32);
        EXPECT_EQ(dst.type(), CV_8U);
    }
    {
        cv::Mat empty_f32(0, 64, CV_32F);
        const auto j = data::convert_descriptors_to_json(empty_f32);
        const cv::Mat dst = data::convert_json_to_descriptors(j);
        EXPECT_EQ(dst.rows, 0);
        EXPECT_EQ(dst.cols, 64);
        EXPECT_EQ(dst.type(), CV_32F);
    }
    // Unsupported or malformed input matrices on serialize
    {
        EXPECT_THROW(data::convert_descriptors_to_json(cv::Mat(0, 64, CV_64F)), std::runtime_error);
        EXPECT_THROW(data::convert_descriptors_to_json(cv::Mat(2, 4, CV_64F)), std::runtime_error);
        EXPECT_THROW(data::convert_descriptors_to_json(cv::Mat(0, 32, CV_8UC3)), std::runtime_error);
        EXPECT_THROW(data::convert_descriptors_to_json(cv::Mat(5, 0, CV_32F)), std::runtime_error);
    }
    // Invalid payloads on deserialize
    {
        const nlohmann::json truncated{{"type", CV_32F}, {"cols", 64}, {"rows", 2}, {"encoding", "base64"}, {"data", "AAAA"}};
        EXPECT_THROW(data::convert_json_to_descriptors(truncated), std::runtime_error);
    }
    {
        const nlohmann::json bad_b64{{"type", CV_32F}, {"cols", 1}, {"rows", 1}, {"encoding", "base64"}, {"data", "!!@@"}};
        EXPECT_THROW(data::convert_json_to_descriptors(bad_b64), std::runtime_error);
    }
    {
        // Bad padding, bad length, non-canonical trailing bits
        for (const char* bad : {"AAA", "AA=A", "AA==AAAA", "AB=="}) {
            const nlohmann::json j{{"type", CV_8U}, {"cols", 1}, {"rows", 1}, {"encoding", "base64"}, {"data", bad}};
            EXPECT_THROW(data::convert_json_to_descriptors(j), std::runtime_error);
        }
    }
    {
        const nlohmann::json bad_type{{"type", CV_64F}, {"cols", 1}, {"rows", 1}, {"encoding", "base64"}, {"data", "AAAAAAAAAAA="}};
        EXPECT_THROW(data::convert_json_to_descriptors(bad_type), std::runtime_error);
    }
    {
        const nlohmann::json nonempty_zero_rows{{"type", CV_32F}, {"cols", 64}, {"rows", 0}, {"encoding", "base64"}, {"data", "AAAA"}};
        EXPECT_THROW(data::convert_json_to_descriptors(nonempty_zero_rows), std::runtime_error);
    }
    {
        const nlohmann::json zero_cols{{"type", CV_32F}, {"cols", 0}, {"rows", 2}, {"encoding", "base64"}, {"data", ""}};
        EXPECT_THROW(data::convert_json_to_descriptors(zero_cols), std::runtime_error);
    }
    {
        // Legacy array with wrong element count
        const nlohmann::json short_row = nlohmann::json::array({nlohmann::json::array({1, 2, 3, 4, 5, 6, 7})});
        EXPECT_THROW(data::convert_json_to_descriptors(short_row), std::runtime_error);
        const nlohmann::json long_row = nlohmann::json::array({nlohmann::json::array({1, 2, 3, 4, 5, 6, 7, 8, 9})});
        EXPECT_THROW(data::convert_json_to_descriptors(long_row), std::runtime_error);
    }
}
