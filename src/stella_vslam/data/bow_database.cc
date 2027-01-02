#include "stella_vslam/data/frame.h"
#include "stella_vslam/data/keyframe.h"
#include "stella_vslam/data/bow_database.h"
#include "stella_vslam/data/bow_vocabulary.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include <spdlog/spdlog.h>

namespace stella_vslam {
namespace data {

bow_database::bow_database(bow_vocabulary* bow_vocab)
    : bow_vocab_(bow_vocab) {
    spdlog::debug("CONSTRUCT: data::bow_database");
}

bow_database::~bow_database() {
    clear();
    spdlog::debug("DESTRUCT: data::bow_database");
}

void bow_database::add_keyframe(const std::shared_ptr<keyframe>& keyfrm) {
    if (!keyfrm) {
        return;
    }

    std::lock_guard<std::mutex> lock(mtx_);

    if (!registered_keyfrm_ids_.insert(keyfrm->id_).second) {
        return;
    }

    // Append keyframe and its word weight to the corresponding index in keyframes_in_node_ list
    for (const auto& node_id_and_weight : keyfrm->bow_vec_) {
        keyfrms_in_node_[node_id_and_weight.first].emplace_back(
            keyfrm, static_cast<float>(node_id_and_weight.second));
    }
}

void bow_database::erase_keyframe(const std::shared_ptr<keyframe>& keyfrm) {
    if (!keyfrm) {
        return;
    }

    std::lock_guard<std::mutex> lock(mtx_);

    if (registered_keyfrm_ids_.erase(keyfrm->id_) == 0) {
        return;
    }

    // Delete keyframe from the corresponding index in keyframes_in_node_ list
    for (const auto& node_id_and_weight : keyfrm->bow_vec_) {
        // first: node ID, second: weight
        if (!static_cast<bool>(keyfrms_in_node_.count(node_id_and_weight.first))) {
            continue;
        }
        // Obtain keyframe which shares word
        auto& keyfrms_in_node = keyfrms_in_node_.at(node_id_and_weight.first);

        // std::list::erase only accepts iterator
        for (auto itr = keyfrms_in_node.begin(), lend = keyfrms_in_node.end(); itr != lend; itr++) {
            if (keyfrm->id_ == itr->first->id_) {
                keyfrms_in_node.erase(itr);
                break;
            }
        }
    }
}

void bow_database::clear() {
    std::lock_guard<std::mutex> lock(mtx_);
    spdlog::info("clear BoW database");
    keyfrms_in_node_.clear();
    registered_keyfrm_ids_.clear();
}

std::vector<std::shared_ptr<keyframe>> bow_database::acquire_keyframes(const bow_vector& bow_vec, const float min_score,
                                                                       const float num_common_words_thr_ratio,
                                                                       const std::set<std::shared_ptr<keyframe>>& keyfrms_to_reject) {
    // Step 1.
    // Count up the number of nodes, words which are shared with query_keyframe, for all the keyframes in DoW database

    const auto num_common_words = compute_num_common_words(bow_vec, keyfrms_to_reject);
    if (num_common_words.empty()) {
        return std::vector<std::shared_ptr<keyframe>>();
    }

    // Set min_num_common_words_thr as 80 percentile of max_num_common_words
    // for the following selection of candidate keyframes.
    // (Delete frames from candidates if it has less shared words than 80% of the max_num_common_words)
    unsigned int max_num_common_words = 0;
    for (const auto& keyfrm_num_common_words_pair : num_common_words) {
        if (max_num_common_words < keyfrm_num_common_words_pair.second) {
            max_num_common_words = keyfrm_num_common_words_pair.second;
        }
    }
    const auto min_num_common_words_thr = static_cast<unsigned int>(num_common_words_thr_ratio * max_num_common_words);

    // Step 2.
    // Collect keyframe candidates which have more shared words than min_num_common_words_thr
    // by calculating similarity score between each candidate and the query keyframe.

    float best_score = min_score;
    const auto scores = compute_scores(num_common_words, bow_vec, min_num_common_words_thr, min_score, best_score);
    if (scores.empty()) {
        return std::vector<std::shared_ptr<keyframe>>();
    }

    std::unordered_set<std::shared_ptr<keyframe>> final_candidates;
    for (const auto& keyfrm_score : scores) {
        const auto keyfrm = keyfrm_score.first;
        final_candidates.insert(keyfrm);
    }
    return std::vector<std::shared_ptr<keyframe>>(final_candidates.begin(), final_candidates.end());
}

std::vector<std::shared_ptr<keyframe>> bow_database::acquire_keyframes_tfidf(
    const bow_vector& bow_vec,
    const unsigned int top_k,
    const float max_word_df_ratio,
    const std::set<std::shared_ptr<keyframe>>& keyfrms_to_reject) const {
    if (top_k == 0 || bow_vec.empty()) {
        return {};
    }

    std::unordered_set<unsigned int> reject_ids;
    reject_ids.reserve(keyfrms_to_reject.size() * 2 + 1);
    for (const auto& kf : keyfrms_to_reject) {
        if (kf) {
            reject_ids.insert(kf->id_);
        }
    }

    std::unordered_map<unsigned int, std::pair<std::shared_ptr<keyframe>, float>> scores;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        const size_t num_kfs = registered_keyfrm_ids_.size();
        if (num_kfs == 0) {
            return {};
        }

        const size_t max_df = (max_word_df_ratio > 0.0f && max_word_df_ratio < 1.0f && num_kfs >= 20)
                                  ? std::max<size_t>(20, static_cast<size_t>(max_word_df_ratio * static_cast<float>(num_kfs)))
                                  : num_kfs;

        for (const auto& node_id_and_weight : bow_vec) {
            const auto itr = keyfrms_in_node_.find(node_id_and_weight.first);
            if (itr == keyfrms_in_node_.end()) {
                continue;
            }
            const auto& posting = itr->second;
            const size_t df = posting.size();
            if (df == 0 || df > max_df) {
                continue;
            }
            // Smooth IDF: strictly positive for all 1 <= df <= num_kfs (including num_kfs == 1)
            const float idf = std::log(static_cast<float>(num_kfs + 1) / static_cast<float>(df));
            const float qw = static_cast<float>(node_id_and_weight.second) * idf;
            const float qw_idf = qw * idf;

            for (const auto& entry : posting) {
                const auto& kf = entry.first;
                if (!kf || kf->will_be_erased() || reject_ids.count(kf->id_)) {
                    continue;
                }
                auto& acc = scores[kf->id_];
                if (!acc.first) {
                    acc.first = kf;
                }
                acc.second += qw_idf * entry.second;
            }
        }
    }

    if (scores.empty()) {
        return {};
    }

    std::vector<std::pair<float, std::shared_ptr<keyframe>>> ranked;
    ranked.reserve(scores.size());
    for (auto& kv : scores) {
        ranked.emplace_back(kv.second.second, std::move(kv.second.first));
    }

    const size_t k = std::min<size_t>(top_k, ranked.size());
    std::partial_sort(ranked.begin(), ranked.begin() + static_cast<std::ptrdiff_t>(k), ranked.end(),
                      [](const std::pair<float, std::shared_ptr<keyframe>>& a,
                         const std::pair<float, std::shared_ptr<keyframe>>& b) {
                          if (a.first != b.first) {
                              return a.first > b.first;
                          }
                          return a.second->id_ < b.second->id_;
                      });

    std::vector<std::shared_ptr<keyframe>> results;
    results.reserve(k);
    for (size_t i = 0; i < k; ++i) {
        results.push_back(std::move(ranked[i].second));
    }
    return results;
}

std::unordered_map<std::shared_ptr<keyframe>, unsigned int>
bow_database::compute_num_common_words(const bow_vector& bow_vec,
                                       const std::set<std::shared_ptr<keyframe>>& keyfrms_to_reject) const {
    std::unordered_map<std::shared_ptr<keyframe>, unsigned int> num_common_words;

    std::lock_guard<std::mutex> lock(mtx_);

    // Count the number of shared words for keyframes which share the word with the query keyframe
    for (const auto& node_id_and_weight : bow_vec) {
        // first: node ID, second: weight
        // If not in the BoW database, continue
        if (!static_cast<bool>(keyfrms_in_node_.count(node_id_and_weight.first))) {
            continue;
        }
        // Get a keyframe which shares the word (node ID) with the query
        const auto& keyfrms_in_node = keyfrms_in_node_.at(node_id_and_weight.first);
        // For each keyframe, increase shared word number one by one
        for (const auto& entry : keyfrms_in_node) {
            const auto& keyfrm_in_node = entry.first;
            // If far enough from the query keyframe, store it as the initial loop candidates
            if (!static_cast<bool>(keyfrms_to_reject.count(keyfrm_in_node))) {
                // Initialize if not in num_common_words
                if (!static_cast<bool>(num_common_words.count(keyfrm_in_node))) {
                    num_common_words[keyfrm_in_node] = 0;
                }
                // Count up the number of words
                ++num_common_words.at(keyfrm_in_node);
            }
        }
    }

    return num_common_words;
}

std::unordered_map<std::shared_ptr<keyframe>, float>
bow_database::compute_scores(const std::unordered_map<std::shared_ptr<keyframe>, unsigned int>& num_common_words,
                             const bow_vector& bow_vec,
                             const unsigned int min_num_common_words_thr,
                             const float min_score,
                             float& best_score) const {
    std::unordered_map<std::shared_ptr<keyframe>, float> scores;

    best_score = min_score;

    for (const auto& keyfrm_num_common_words_pair : num_common_words) {
        const auto& keyfrm = keyfrm_num_common_words_pair.first;
        if (min_num_common_words_thr < keyfrm_num_common_words_pair.second) {
            // Calculate similarity score with query keyframe
            // for the keyframes which have more shared words than minimum common words
            const auto score = data::bow_vocabulary_util::score(bow_vocab_, bow_vec, keyfrm->bow_vec_);
            if (min_score > score) {
                continue;
            }
            if (best_score < score) {
                best_score = score;
            }
            // Store score
            scores[keyfrm] = score;
        }
    }

    return scores;
}

} // namespace data
} // namespace stella_vslam
