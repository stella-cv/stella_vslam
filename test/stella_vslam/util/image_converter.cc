#include "stella_vslam/util/image_converter.h"

#include <gtest/gtest.h>

using namespace stella_vslam;

TEST(image_converter, convert_to_rgb) {
    // Empty Mat -> safe no-op
    {
        cv::Mat img;
        util::convert_to_rgb(img, camera::color_order_t::Gray);
        EXPECT_TRUE(img.empty());
    }
    // 1-channel Gray -> RGB
    {
        cv::Mat src(2, 2, CV_8UC1, cv::Scalar(42));
        cv::Mat img = src;
        util::convert_to_rgb(img, camera::color_order_t::Gray);
        EXPECT_EQ(img.type(), CV_8UC3);
        EXPECT_EQ(img.at<cv::Vec3b>(0, 0), cv::Vec3b(42, 42, 42));
    }
    // 3-channel BGR -> RGB without mutating shared source buffer
    {
        cv::Mat src(2, 2, CV_8UC3, cv::Scalar(10, 20, 30)); // B=10, G=20, R=30
        cv::Mat img = src;
        util::convert_to_rgb(img, camera::color_order_t::BGR);
        EXPECT_EQ(img.type(), CV_8UC3);
        EXPECT_EQ(img.at<cv::Vec3b>(0, 0), cv::Vec3b(30, 20, 10));
        EXPECT_EQ(src.at<cv::Vec3b>(0, 0), cv::Vec3b(10, 20, 30));
    }
    // 3-channel RGB / Gray -> unchanged
    {
        cv::Mat src(2, 2, CV_8UC3, cv::Scalar(30, 20, 10));
        cv::Mat img = src;
        util::convert_to_rgb(img, camera::color_order_t::RGB);
        EXPECT_EQ(img.type(), CV_8UC3);
        EXPECT_EQ(img.at<cv::Vec3b>(0, 0), cv::Vec3b(30, 20, 10));

        cv::Mat img_gray_order = src;
        util::convert_to_rgb(img_gray_order, camera::color_order_t::Gray);
        EXPECT_EQ(img_gray_order.type(), CV_8UC3);
        EXPECT_EQ(img_gray_order.at<cv::Vec3b>(0, 0), cv::Vec3b(30, 20, 10));
    }
    // 4-channel BGRA -> RGB
    {
        cv::Mat src(2, 2, CV_8UC4, cv::Scalar(10, 20, 30, 255));
        cv::Mat img = src;
        util::convert_to_rgb(img, camera::color_order_t::BGR);
        EXPECT_EQ(img.type(), CV_8UC3);
        EXPECT_EQ(img.at<cv::Vec3b>(0, 0), cv::Vec3b(30, 20, 10));
    }
    // 4-channel RGBA / Gray -> RGB
    {
        cv::Mat src(2, 2, CV_8UC4, cv::Scalar(30, 20, 10, 255));
        cv::Mat img = src;
        util::convert_to_rgb(img, camera::color_order_t::RGB);
        EXPECT_EQ(img.type(), CV_8UC3);
        EXPECT_EQ(img.at<cv::Vec3b>(0, 0), cv::Vec3b(30, 20, 10));

        cv::Mat img_gray_order = src;
        util::convert_to_rgb(img_gray_order, camera::color_order_t::Gray);
        EXPECT_EQ(img_gray_order.type(), CV_8UC3);
        EXPECT_EQ(img_gray_order.at<cv::Vec3b>(0, 0), cv::Vec3b(30, 20, 10));
    }
}
