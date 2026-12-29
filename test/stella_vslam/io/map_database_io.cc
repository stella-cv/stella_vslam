#include "stella_vslam/camera/perspective.h"
#include "stella_vslam/data/camera_database.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/landmark.h"
#include "stella_vslam/data/map_database.h"
#include "stella_vslam/data/orb_params_database.h"
#include "stella_vslam/feature/orb_params.h"
#include "stella_vslam/io/map_database_io_msgpack.h"
#include "stella_vslam/io/map_database_io_sqlite3.h"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <sqlite3.h>

using namespace stella_vslam;

namespace {

class ScopedTempFile {
public:
    explicit ScopedTempFile(const std::string& filename)
        : path_(::testing::TempDir() + filename) {
        std::remove(path_.c_str());
    }
    ~ScopedTempFile() {
        std::remove(path_.c_str());
    }
    const std::string& path() const {
        return path_;
    }

private:
    std::string path_;
};

std::shared_ptr<data::keyframe> make_test_keyframe(
    const unsigned int id,
    camera::base* cam,
    const feature::orb_params* orb_params,
    const cv::Mat& descriptors,
    const Mat44_t& pose_cw) {
    const int n = descriptors.rows;
    std::vector<cv::KeyPoint> keypts;
    keypts.reserve(n);
    for (int i = 0; i < n; ++i) {
        keypts.emplace_back(100.0f + i * 20.0f, 120.0f + i * 10.0f, 31.0f, 0.0f, 1.0f, 0);
    }
    eigen_alloc_vector<Vec3_t> bearings;
    cam->convert_keypoints_to_bearings(keypts, bearings);

    data::frame_observation frm_obs(descriptors, keypts, bearings, {}, {});
    data::bow_vector bow_vec;
    data::bow_feature_vector bow_feat_vec;
    return data::keyframe::make_keyframe(id, 1.0 + id, pose_cw, cam, orb_params, frm_obs, bow_vec, bow_feat_vec);
}

void build_small_map(data::camera_database& cam_db,
                     data::orb_params_database& orb_params_db,
                     data::map_database& map_db,
                     const cv::Mat& descs_kf0,
                     const cv::Mat& descs_kf1) {
    auto* cam = new camera::perspective("test_cam", camera::setup_type_t::Monocular,
                                        camera::color_order_t::RGB, 640, 480, 30.0,
                                        500.0, 500.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    cam_db.add_camera(cam);
    auto* op = new feature::orb_params("test_params", 1.2f, 1, 20, 7);
    orb_params_db.add_orb_params(op);

    Mat44_t pose0 = Mat44_t::Identity();
    Mat44_t pose1 = Mat44_t::Identity();
    pose1(0, 3) = -0.5;

    auto kf0 = make_test_keyframe(0, cam, op, descs_kf0, pose0);
    auto kf1 = make_test_keyframe(1, cam, op, descs_kf1, pose1);
    map_db.add_keyframe(kf0);
    map_db.add_keyframe(kf1);
    map_db.next_keyframe_id_ = 2;

    const int n_lms = std::min(descs_kf0.rows, descs_kf1.rows);
    for (int i = 0; i < n_lms; ++i) {
        auto lm = std::make_shared<data::landmark>(i, 0, Vec3_t(0.1 * i, 0.2, 2.0), kf0, 2, 2);
        lm->add_observation(kf0, i);
        lm->add_observation(kf1, i);
        kf0->add_landmark(lm, i);
        kf1->add_landmark(lm, i);
        lm->compute_descriptor();
        lm->update_mean_normal_and_obs_scale_variance();
        map_db.add_landmark(lm);
    }
    map_db.next_landmark_id_ = n_lms;
    kf0->graph_node_->update_connections(1);
    kf1->graph_node_->update_connections(1);
}

void exec_sql(const std::string& db_path, const char* sql) {
    sqlite3* raw_db = nullptr;
    ASSERT_EQ(sqlite3_open(db_path.c_str(), &raw_db), SQLITE_OK);
    const int rc = sqlite3_exec(raw_db, sql, nullptr, nullptr, nullptr);
    sqlite3_close(raw_db);
    ASSERT_EQ(rc, SQLITE_OK);
}

} // namespace

TEST(map_database_io, sqlite3_and_json_roundtrip_float32_64_non_continuous) {
    cv::Mat full0(6, 80, CV_32F);
    cv::Mat full1(6, 80, CV_32F);
    for (int r = 0; r < full0.rows; ++r) {
        for (int c = 0; c < full0.cols; ++c) {
            full0.at<float>(r, c) = static_cast<float>(r + 1) * 0.05f - static_cast<float>(c) * 0.01f;
            full1.at<float>(r, c) = static_cast<float>(r + 2) * 0.04f + static_cast<float>(c) * 0.005f;
        }
    }
    cv::Mat descs0 = full0(cv::Rect(3, 1, 64, 4));
    cv::Mat descs1 = full1(cv::Rect(5, 1, 64, 4));
    ASSERT_FALSE(descs0.isContinuous());
    ASSERT_FALSE(descs1.isContinuous());
    const cv::Mat expected0 = descs0.clone();
    const cv::Mat expected1 = descs1.clone();

    data::camera_database cam_db_save;
    data::orb_params_database op_db_save;
    data::map_database map_db_save(1);
    build_small_map(cam_db_save, op_db_save, map_db_save, descs0, descs1);

    // 1) MessagePack file save & load round-trip without BoW vocabulary/database
    {
        ScopedTempFile msg_file("test_stella_vslam_float32_map.msg");
        io::map_database_io_msgpack io_msg;
        ASSERT_TRUE(io_msg.save(msg_file.path(), &cam_db_save, &op_db_save, &map_db_save));

        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        data::map_database map_db_load(1);
        ASSERT_TRUE(io_msg.load(msg_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));

        ASSERT_EQ(map_db_load.get_num_keyframes(), 2u);
        ASSERT_EQ(map_db_load.get_num_landmarks(), 4u);
        for (const auto& kf : map_db_load.get_all_keyframes()) {
            const cv::Mat& expected = (kf->id_ == 0) ? expected0 : expected1;
            ASSERT_EQ(kf->frm_obs_.descriptors_.type(), CV_32F);
            ASSERT_EQ(kf->frm_obs_.descriptors_.rows, expected.rows);
            ASSERT_EQ(kf->frm_obs_.descriptors_.cols, expected.cols);
            EXPECT_EQ(std::memcmp(kf->frm_obs_.descriptors_.data, expected.data,
                                  expected.total() * expected.elemSize()),
                      0);
        }
        for (const auto& lm : map_db_load.get_all_landmarks()) {
            ASSERT_TRUE(lm->has_representative_descriptor());
            EXPECT_EQ(lm->get_descriptor().type(), CV_32F);
            EXPECT_EQ(lm->get_descriptor().cols, 64);
        }
    }

    // 1b) Empty MessagePack file must fail cleanly
    {
        ScopedTempFile empty_msg_file("test_stella_vslam_empty_map.msg");
        std::ofstream ofs(empty_msg_file.path(), std::ios::out | std::ios::binary);
        ofs.close();

        io::map_database_io_msgpack io_msg;
        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        data::map_database map_db_load(1);
        EXPECT_FALSE(io_msg.load(empty_msg_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));
    }

    // 2) SQLite3 save & load round-trip
    ScopedTempFile db_file("test_stella_vslam_float32_map.db");
    {
        io::map_database_io_sqlite3 io_db;
        ASSERT_TRUE(io_db.save(db_file.path(), &cam_db_save, &op_db_save, &map_db_save));

        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        op_db_load.add_orb_params(new feature::orb_params("test_params", 1.2f, 1, 20, 7));
        data::map_database map_db_load(1);
        ASSERT_TRUE(io_db.load(db_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));

        ASSERT_EQ(map_db_load.get_num_keyframes(), 2u);
        ASSERT_EQ(map_db_load.get_num_landmarks(), 4u);
        for (const auto& kf : map_db_load.get_all_keyframes()) {
            const cv::Mat& expected = (kf->id_ == 0) ? expected0 : expected1;
            ASSERT_EQ(kf->frm_obs_.descriptors_.type(), CV_32F);
            ASSERT_EQ(kf->frm_obs_.descriptors_.rows, expected.rows);
            ASSERT_EQ(kf->frm_obs_.descriptors_.cols, expected.cols);
            EXPECT_EQ(std::memcmp(kf->frm_obs_.descriptors_.data, expected.data,
                                  expected.total() * expected.elemSize()),
                      0);
        }
        for (const auto& lm : map_db_load.get_all_landmarks()) {
            ASSERT_TRUE(lm->has_representative_descriptor());
            EXPECT_EQ(lm->get_descriptor().type(), CV_32F);
            EXPECT_EQ(lm->get_descriptor().cols, 64);
        }
    }

    // 3) Corrupted descriptor blob size on second keyframe must fail cleanly with no partial state
    {
        exec_sql(db_file.path(), "UPDATE keyframes SET descs = X'01020304' WHERE id = 1;");

        io::map_database_io_sqlite3 io_db;
        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        op_db_load.add_orb_params(new feature::orb_params("test_params", 1.2f, 1, 20, 7));
        data::map_database map_db_load(1);
        EXPECT_FALSE(io_db.load(db_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));
        EXPECT_EQ(map_db_load.get_num_keyframes(), 0u);
    }

    // 4) Zero desc_cols with non-zero keypoints must fail safely (no SIGFPE)
    {
        exec_sql(db_file.path(), "UPDATE keyframes SET desc_cols = 0 WHERE id = 0;");

        io::map_database_io_sqlite3 io_db;
        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        op_db_load.add_orb_params(new feature::orb_params("test_params", 1.2f, 1, 20, 7));
        data::map_database map_db_load(1);
        EXPECT_FALSE(io_db.load(db_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));
        EXPECT_EQ(map_db_load.get_num_keyframes(), 0u);
    }

    // 5) Invalid SQL column type for desc_cols/desc_type must fail safely
    {
        exec_sql(db_file.path(), "UPDATE keyframes SET desc_cols = 'bad', desc_type = 5 WHERE id = 0;");

        io::map_database_io_sqlite3 io_db;
        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        op_db_load.add_orb_params(new feature::orb_params("test_params", 1.2f, 1, 20, 7));
        data::map_database map_db_load(1);
        EXPECT_FALSE(io_db.load(db_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));
        EXPECT_EQ(map_db_load.get_num_keyframes(), 0u);
    }
}

TEST(map_database_io, sqlite3_empty_descriptor_keyframes) {
    cv::Mat empty_default;
    cv::Mat empty_f32(0, 64, CV_32F);

    data::camera_database cam_db_save;
    data::orb_params_database op_db_save;
    data::map_database map_db_save(1);
    build_small_map(cam_db_save, op_db_save, map_db_save, empty_default, empty_f32);

    ScopedTempFile db_file("test_stella_vslam_empty_descs.db");
    io::map_database_io_sqlite3 io_db;
    ASSERT_TRUE(io_db.save(db_file.path(), &cam_db_save, &op_db_save, &map_db_save));

    data::camera_database cam_db_load;
    data::orb_params_database op_db_load;
    op_db_load.add_orb_params(new feature::orb_params("test_params", 1.2f, 1, 20, 7));
    data::map_database map_db_load(1);
    ASSERT_TRUE(io_db.load(db_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));

    ASSERT_EQ(map_db_load.get_num_keyframes(), 2u);
    for (const auto& kf : map_db_load.get_all_keyframes()) {
        EXPECT_EQ(kf->frm_obs_.descriptors_.rows, 0);
        if (kf->id_ == 0) {
            EXPECT_EQ(kf->frm_obs_.descriptors_.cols, 0);
            EXPECT_EQ(kf->frm_obs_.descriptors_.type(), CV_8U);
        }
        else {
            EXPECT_EQ(kf->frm_obs_.descriptors_.cols, 64);
            EXPECT_EQ(kf->frm_obs_.descriptors_.type(), CV_32F);
        }
    }
}

TEST(map_database_io, sqlite3_legacy_13_and_11_column_binary_32_compat) {
    cv::Mat descs0(3, 32, CV_8U);
    cv::Mat descs1(3, 32, CV_8U);
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 32; ++c) {
            descs0.at<uint8_t>(r, c) = static_cast<uint8_t>((r * 31 + c) & 0xFF);
            descs1.at<uint8_t>(r, c) = static_cast<uint8_t>((r * 17 + c * 3) & 0xFF);
        }
    }

    data::camera_database cam_db_save;
    data::orb_params_database op_db_save;
    data::map_database map_db_save(1);
    build_small_map(cam_db_save, op_db_save, map_db_save, descs0, descs1);

    // 1) Legacy 13-column schema (without desc_cols, desc_type)
    {
        ScopedTempFile db_file("test_stella_vslam_legacy13_orb.db");
        io::map_database_io_sqlite3 io_db;
        ASSERT_TRUE(io_db.save(db_file.path(), &cam_db_save, &op_db_save, &map_db_save));

        exec_sql(db_file.path(),
                 "CREATE TABLE keyframes_legacy("
                 "id INTEGER PRIMARY KEY, src_frm_id INTEGER, ts REAL, cam BLOB, orb_params BLOB, "
                 "pose_cw BLOB, n_keypts INTEGER, undist_keypts BLOB, x_rights BLOB, depths BLOB, "
                 "descs BLOB, n_markers INTEGER, markers BLOB);"
                 "INSERT INTO keyframes_legacy SELECT id, src_frm_id, ts, cam, orb_params, pose_cw, "
                 "n_keypts, undist_keypts, x_rights, depths, descs, n_markers, markers FROM keyframes;"
                 "DROP TABLE keyframes;"
                 "ALTER TABLE keyframes_legacy RENAME TO keyframes;");

        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        op_db_load.add_orb_params(new feature::orb_params("test_params", 1.2f, 1, 20, 7));
        data::map_database map_db_load(1);
        ASSERT_TRUE(io_db.load(db_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));

        ASSERT_EQ(map_db_load.get_num_keyframes(), 2u);
        for (const auto& kf : map_db_load.get_all_keyframes()) {
            const cv::Mat& expected = (kf->id_ == 0) ? descs0 : descs1;
            ASSERT_EQ(kf->frm_obs_.descriptors_.type(), CV_8U);
            ASSERT_EQ(kf->frm_obs_.descriptors_.rows, expected.rows);
            ASSERT_EQ(kf->frm_obs_.descriptors_.cols, 32);
            EXPECT_EQ(std::memcmp(kf->frm_obs_.descriptors_.data, expected.data,
                                  expected.total() * expected.elemSize()),
                      0);
        }
    }

    // 2) Legacy 11-column pre-marker schema (without n_markers, markers, desc_cols, desc_type)
    {
        ScopedTempFile db_file("test_stella_vslam_legacy11_orb.db");
        io::map_database_io_sqlite3 io_db;
        ASSERT_TRUE(io_db.save(db_file.path(), &cam_db_save, &op_db_save, &map_db_save));

        exec_sql(db_file.path(),
                 "CREATE TABLE keyframes_legacy("
                 "id INTEGER PRIMARY KEY, src_frm_id INTEGER, ts REAL, cam BLOB, orb_params BLOB, "
                 "pose_cw BLOB, n_keypts INTEGER, undist_keypts BLOB, x_rights BLOB, depths BLOB, "
                 "descs BLOB);"
                 "INSERT INTO keyframes_legacy SELECT id, src_frm_id, ts, cam, orb_params, pose_cw, "
                 "n_keypts, undist_keypts, x_rights, depths, descs FROM keyframes;"
                 "DROP TABLE keyframes;"
                 "ALTER TABLE keyframes_legacy RENAME TO keyframes;");

        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        op_db_load.add_orb_params(new feature::orb_params("test_params", 1.2f, 1, 20, 7));
        data::map_database map_db_load(1);
        ASSERT_TRUE(io_db.load(db_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));

        ASSERT_EQ(map_db_load.get_num_keyframes(), 2u);
        for (const auto& kf : map_db_load.get_all_keyframes()) {
            const cv::Mat& expected = (kf->id_ == 0) ? descs0 : descs1;
            ASSERT_EQ(kf->frm_obs_.descriptors_.type(), CV_8U);
            ASSERT_EQ(kf->frm_obs_.descriptors_.rows, expected.rows);
            ASSERT_EQ(kf->frm_obs_.descriptors_.cols, 32);
            EXPECT_EQ(std::memcmp(kf->frm_obs_.descriptors_.data, expected.data,
                                  expected.total() * expected.elemSize()),
                      0);
        }
    }

    // 3) 15-column schema with NULL desc_cols and desc_type falls back to CV_8U, 32 cols
    {
        ScopedTempFile db_file("test_stella_vslam_null_meta_orb.db");
        io::map_database_io_sqlite3 io_db;
        ASSERT_TRUE(io_db.save(db_file.path(), &cam_db_save, &op_db_save, &map_db_save));
        exec_sql(db_file.path(), "UPDATE keyframes SET desc_cols = NULL, desc_type = NULL;");

        data::camera_database cam_db_load;
        data::orb_params_database op_db_load;
        op_db_load.add_orb_params(new feature::orb_params("test_params", 1.2f, 1, 20, 7));
        data::map_database map_db_load(1);
        ASSERT_TRUE(io_db.load(db_file.path(), &cam_db_load, &op_db_load, &map_db_load, nullptr, nullptr));

        ASSERT_EQ(map_db_load.get_num_keyframes(), 2u);
        for (const auto& kf : map_db_load.get_all_keyframes()) {
            const cv::Mat& expected = (kf->id_ == 0) ? descs0 : descs1;
            ASSERT_EQ(kf->frm_obs_.descriptors_.type(), CV_8U);
            ASSERT_EQ(kf->frm_obs_.descriptors_.cols, 32);
            EXPECT_EQ(std::memcmp(kf->frm_obs_.descriptors_.data, expected.data,
                                  expected.total() * expected.elemSize()),
                      0);
        }
    }
}
