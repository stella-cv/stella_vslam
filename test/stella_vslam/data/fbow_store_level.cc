#include "stella_vslam/data/bow_vocabulary.h"

#ifndef USE_DBOW2
#include <fbow/vocabulary_creator.h>
#endif

#include <opencv2/core/mat.hpp>
#include <gtest/gtest.h>

#ifndef USE_DBOW2

using namespace stella_vslam;

TEST(bow_vocabulary, compute_bow_uses_fbow_store_level_2) {
    constexpr int num_descs = 300;
    cv::Mat descs(num_descs, 32, CV_8UC1);
    cv::RNG rng(42);
    rng.fill(descs, cv::RNG::UNIFORM, 0, 256);

    data::bow_vocabulary vocab;
    fbow::VocabularyCreator creator;
    fbow::VocabularyCreator::Params params;
    params.k = 3;
    params.L = 5;
    params.nthreads = 1;
    params.maxIters = 5;
    params.verbose = false;
    creator.create(vocab, descs, "test_orb", params);
    ASSERT_TRUE(vocab.isValid());

    data::bow_vector bow_vec;
    data::bow_feature_vector bow_feat_vec;
    data::bow_vocabulary_util::compute_bow(&vocab, descs, bow_vec, bow_feat_vec);

    data::bow_vector ref_bow_vec_2;
    data::bow_feature_vector ref_feat_vec_2;
    vocab.transform(descs, 2, ref_bow_vec_2, ref_feat_vec_2);

    data::bow_vector ref_bow_vec_4;
    data::bow_feature_vector ref_feat_vec_4;
    vocab.transform(descs, 4, ref_bow_vec_4, ref_feat_vec_4);

    // Must match storeLevel=2 (DBoW2 levelsup=4 equivalent for L=6)
    EXPECT_EQ(bow_feat_vec, ref_feat_vec_2);
    EXPECT_GT(bow_feat_vec.size(), 1u);
    EXPECT_LE(bow_feat_vec.size(), 9u); // k^2 = 3^2

    // Must not over-fragment to storeLevel=4
    EXPECT_LT(bow_feat_vec.size(), ref_feat_vec_4.size());

    size_t total_features = 0;
    for (const auto& entry : bow_feat_vec) {
        total_features += entry.second.size();
    }
    EXPECT_EQ(total_features, static_cast<size_t>(num_descs));
}

#endif // USE_DBOW2
