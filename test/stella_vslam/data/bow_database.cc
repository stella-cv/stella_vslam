#include "stella_vslam/camera/equirectangular.h"
#include "stella_vslam/data/bow_database.h"
#include "stella_vslam/data/bow_vocabulary.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/feature/orb_params.h"

#include <gtest/gtest.h>

using namespace stella_vslam;

namespace {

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

std::shared_ptr<data::keyframe> make_kf(
    unsigned int id,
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
    return data::keyframe::make_keyframe(id, static_cast<double>(id), Mat44_t::Identity(), camera, orb_params, obs, bow_vec, bow_feat_vec);
}

struct bow_db_fixture {
    camera::equirectangular camera{"test_eq", camera::color_order_t::RGB, 1920, 960, 30.0};
    feature::orb_params orb_params{"test_orb", 1.2f, 1, 20, 7};
    data::bow_vocabulary bow_vocab;
    data::bow_database bow_db{&bow_vocab};
};

} // namespace

TEST(bow_database_tfidf, rare_word_outranks_common_word_and_tie_breaks_by_id) {
    bow_db_fixture fx;

    // Word 1 appears in 5 KFs (common), word 2 appears in 1 KF (rare)
    std::vector<std::shared_ptr<data::keyframe>> kfs;
    for (unsigned int i = 0; i < 5; ++i) {
        std::vector<std::pair<unsigned int, double>> words;
        words.push_back(std::make_pair(1u, 1.0));
        if (i == 3) {
            words.push_back(std::make_pair(2u, 1.0));
        }
        auto kf = make_kf(10u + i, &fx.camera, &fx.orb_params, make_bow_vec(words));
        fx.bow_db.add_keyframe(kf);
        kfs.push_back(kf);
    }

    const data::bow_vector q = make_bow_vec({std::make_pair(1u, 1.0), std::make_pair(2u, 1.0)});
    const auto res = fx.bow_db.acquire_keyframes_tfidf(q, 5, 0.15f);
    ASSERT_EQ(res.size(), 5u);
    // KF 13 has both the rare word 2 and common word 1 -> must rank first
    EXPECT_EQ(res[0]->id_, 13u);
    // Remaining 4 tie on word 1 only -> deterministic ascending ID order
    EXPECT_EQ(res[1]->id_, 10u);
    EXPECT_EQ(res[2]->id_, 11u);
    EXPECT_EQ(res[3]->id_, 12u);
    EXPECT_EQ(res[4]->id_, 14u);
}

TEST(bow_database_tfidf, stopword_pruning_thresholds) {
    bow_db_fixture fx;

    // Build 200 KFs where word 99 is present in 50 KFs (25% > 15% cap, > 20 floor),
    // and word 7 is present only in KF 42.
    for (unsigned int i = 0; i < 200; ++i) {
        std::vector<std::pair<unsigned int, double>> words;
        if (i < 50) {
            words.push_back(std::make_pair(99u, 1.0));
        }
        if (i == 42) {
            words.push_back(std::make_pair(7u, 1.0));
        }
        fx.bow_db.add_keyframe(make_kf(i, &fx.camera, &fx.orb_params, make_bow_vec(words)));
    }

    const data::bow_vector q_stop = make_bow_vec({std::make_pair(99u, 1.0)});
    // With max_word_df_ratio = 0.15 (max_df = max(20, 30) = 30), word 99 (df=50) is pruned
    EXPECT_TRUE(fx.bow_db.acquire_keyframes_tfidf(q_stop, 10, 0.15f).empty());
    // With max_word_df_ratio = 0.0 or 1.0, pruning is disabled
    EXPECT_EQ(fx.bow_db.acquire_keyframes_tfidf(q_stop, 10, 0.0f).size(), 10u);
    EXPECT_EQ(fx.bow_db.acquire_keyframes_tfidf(q_stop, 10, 1.0f).size(), 10u);

    const data::bow_vector q_both = make_bow_vec({std::make_pair(99u, 1.0), std::make_pair(7u, 1.0)});
    const auto res = fx.bow_db.acquire_keyframes_tfidf(q_both, 5, 0.15f);
    ASSERT_EQ(res.size(), 1u);
    EXPECT_EQ(res[0]->id_, 42u);
}

TEST(bow_database_tfidf, smooth_idf_handles_all_kf_common_word_and_single_kf) {
    bow_db_fixture fx;

    const data::bow_vector bv_common = make_bow_vec({std::make_pair(1u, 1.0)});
    auto kf0 = make_kf(0u, &fx.camera, &fx.orb_params, bv_common);
    fx.bow_db.add_keyframe(kf0);

    // Single-KF DB where df == num_kfs == 1 must still return KF 0
    const auto res1 = fx.bow_db.acquire_keyframes_tfidf(bv_common, 5, 0.15f);
    ASSERT_EQ(res1.size(), 1u);
    EXPECT_EQ(res1[0]->id_, 0u);

    // Three-KF DB where word 1 appears in all 3 KFs (df == num_kfs == 3)
    fx.bow_db.add_keyframe(make_kf(1u, &fx.camera, &fx.orb_params, bv_common));
    fx.bow_db.add_keyframe(make_kf(2u, &fx.camera, &fx.orb_params, bv_common));
    const auto res3 = fx.bow_db.acquire_keyframes_tfidf(bv_common, 5, 0.15f);
    ASSERT_EQ(res3.size(), 3u);
    EXPECT_EQ(res3[0]->id_, 0u);
    EXPECT_EQ(res3[1]->id_, 1u);
    EXPECT_EQ(res3[2]->id_, 2u);
}

TEST(bow_database_tfidf, handles_guards_duplicates_erasure_and_edge_cases) {
    bow_db_fixture fx;

    const data::bow_vector bv = make_bow_vec({std::make_pair(5u, 1.0)});
    auto kf0 = make_kf(0u, &fx.camera, &fx.orb_params, bv);
    auto kf1 = make_kf(1u, &fx.camera, &fx.orb_params, bv);
    auto kf_erased = make_kf(2u, &fx.camera, &fx.orb_params, bv);
    auto kf_unreg = make_kf(99u, &fx.camera, &fx.orb_params, bv);

    // Null guards and duplicate add / unknown erase
    fx.bow_db.add_keyframe(nullptr);
    fx.bow_db.erase_keyframe(nullptr);
    fx.bow_db.erase_keyframe(kf_unreg);
    fx.bow_db.add_keyframe(kf0);
    fx.bow_db.add_keyframe(kf0); // duplicate must be ignored
    fx.bow_db.add_keyframe(kf1);
    fx.bow_db.add_keyframe(kf_erased);

    // Reject set + empty query + top_k == 0 + top_k > N
    EXPECT_TRUE(fx.bow_db.acquire_keyframes_tfidf(bv, 0, 0.15f).empty());
    EXPECT_TRUE(fx.bow_db.acquire_keyframes_tfidf(data::bow_vector(), 5, 0.15f).empty());

    std::set<std::shared_ptr<data::keyframe>> reject;
    reject.insert(kf0);
    const auto res_rej = fx.bow_db.acquire_keyframes_tfidf(bv, 10, 0.15f, reject);
    ASSERT_EQ(res_rej.size(), 2u);
    EXPECT_EQ(res_rej[0]->id_, 1u);
    EXPECT_EQ(res_rej[1]->id_, 2u);

    // Erasing kf_erased removes it cleanly
    fx.bow_db.erase_keyframe(kf_erased);
    const auto res_after_erase = fx.bow_db.acquire_keyframes_tfidf(bv, 10, 0.15f);
    ASSERT_EQ(res_after_erase.size(), 2u);
    EXPECT_EQ(res_after_erase[0]->id_, 0u);
    EXPECT_EQ(res_after_erase[1]->id_, 1u);
}
