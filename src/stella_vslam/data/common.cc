#include "stella_vslam/data/common.h"
#include "stella_vslam/data/frame_observation.h"
#include "stella_vslam/camera/perspective.h"
#include "stella_vslam/camera/fisheye.h"
#include "stella_vslam/camera/equirectangular.h"
#include "stella_vslam/camera/radial_division.h"

#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

namespace stella_vslam {
namespace data {

namespace {

bool is_supported_descriptor_type(const int cv_type) {
    return cv_type == CV_8UC1 || cv_type == CV_32FC1;
}

std::string base64_encode(const uint8_t* data, const size_t len) {
    static const char kTable[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve(((len / 3) + (len % 3 != 0 ? 1 : 0)) * 4);
    size_t i = 0;
    while (i + 3 <= len) {
        const uint32_t v = (static_cast<uint32_t>(data[i]) << 16)
                           | (static_cast<uint32_t>(data[i + 1]) << 8)
                           | static_cast<uint32_t>(data[i + 2]);
        out.push_back(kTable[(v >> 18) & 0x3F]);
        out.push_back(kTable[(v >> 12) & 0x3F]);
        out.push_back(kTable[(v >> 6) & 0x3F]);
        out.push_back(kTable[v & 0x3F]);
        i += 3;
    }
    const size_t rem = len - i;
    if (rem == 1) {
        const uint32_t v = static_cast<uint32_t>(data[i]) << 16;
        out.push_back(kTable[(v >> 18) & 0x3F]);
        out.push_back(kTable[(v >> 12) & 0x3F]);
        out.push_back('=');
        out.push_back('=');
    }
    else if (rem == 2) {
        const uint32_t v = (static_cast<uint32_t>(data[i]) << 16)
                           | (static_cast<uint32_t>(data[i + 1]) << 8);
        out.push_back(kTable[(v >> 18) & 0x3F]);
        out.push_back(kTable[(v >> 12) & 0x3F]);
        out.push_back(kTable[(v >> 6) & 0x3F]);
        out.push_back('=');
    }
    return out;
}

bool base64_decode(const std::string& input, std::vector<uint8_t>& out) {
    out.clear();
    if (input.empty()) {
        return true;
    }
    if (input.size() % 4 != 0) {
        return false;
    }

    auto decode_char = [](const unsigned char c) -> int {
        if (c >= 'A' && c <= 'Z') {
            return c - 'A';
        }
        if (c >= 'a' && c <= 'z') {
            return c - 'a' + 26;
        }
        if (c >= '0' && c <= '9') {
            return c - '0' + 52;
        }
        if (c == '+') {
            return 62;
        }
        if (c == '/') {
            return 63;
        }
        return -1;
    };

    const size_t n = input.size();
    size_t pad = 0;
    if (input[n - 1] == '=') {
        ++pad;
    }
    if (input[n - 2] == '=') {
        ++pad;
    }
    out.reserve((n / 4) * 3 - pad);

    for (size_t i = 0; i < n; i += 4) {
        const bool is_last = (i + 4 == n);
        const int v0 = decode_char(static_cast<unsigned char>(input[i]));
        const int v1 = decode_char(static_cast<unsigned char>(input[i + 1]));
        if (v0 < 0 || v1 < 0) {
            out.clear();
            return false;
        }
        const bool p2 = (input[i + 2] == '=');
        const bool p3 = (input[i + 3] == '=');
        if ((p2 || p3) && !is_last) {
            out.clear();
            return false;
        }
        if (p2 && !p3) {
            out.clear();
            return false;
        }

        const int v2 = p2 ? 0 : decode_char(static_cast<unsigned char>(input[i + 2]));
        const int v3 = p3 ? 0 : decode_char(static_cast<unsigned char>(input[i + 3]));
        if (v2 < 0 || v3 < 0) {
            out.clear();
            return false;
        }
        if ((p2 && (v1 & 0x0F) != 0) || (!p2 && p3 && (v2 & 0x03) != 0)) {
            out.clear();
            return false;
        }

        const uint32_t triple = (static_cast<uint32_t>(v0) << 18)
                                | (static_cast<uint32_t>(v1) << 12)
                                | (static_cast<uint32_t>(v2) << 6)
                                | static_cast<uint32_t>(v3);
        out.push_back(static_cast<uint8_t>((triple >> 16) & 0xFF));
        if (!p2) {
            out.push_back(static_cast<uint8_t>((triple >> 8) & 0xFF));
        }
        if (!p3) {
            out.push_back(static_cast<uint8_t>(triple & 0xFF));
        }
    }
    return true;
}

} // namespace

nlohmann::json convert_rotation_to_json(const Mat33_t& rot_cw) {
    const Quat_t quat_cw(rot_cw);
    return {quat_cw.x(), quat_cw.y(), quat_cw.z(), quat_cw.w()};
}

Mat33_t convert_json_to_rotation(const nlohmann::json& json_rot_cw) {
    const Quat_t quat_cw(json_rot_cw.get<std::vector<double>>().data());
    return quat_cw.toRotationMatrix();
}

nlohmann::json convert_translation_to_json(const Vec3_t& trans_cw) {
    return {trans_cw(0), trans_cw(1), trans_cw(2)};
}

Vec3_t convert_json_to_translation(const nlohmann::json& json_trans_cw) {
    const Vec3_t trans_cw(json_trans_cw.get<std::vector<double>>().data());
    return trans_cw;
}

nlohmann::json convert_keypoints_to_json(const std::vector<cv::KeyPoint>& keypts) {
    std::vector<nlohmann::json> json_keypts(keypts.size());
    for (unsigned int idx = 0; idx < keypts.size(); ++idx) {
        json_keypts.at(idx) = {{"pt", {keypts.at(idx).pt.x, keypts.at(idx).pt.y}},
                               {"ang", keypts.at(idx).angle},
                               {"oct", static_cast<unsigned int>(keypts.at(idx).octave)}};
    }
    return json_keypts;
}

std::vector<cv::KeyPoint> convert_json_to_keypoints(const nlohmann::json& json_keypts) {
    std::vector<cv::KeyPoint> keypts(json_keypts.size());
    for (unsigned int idx = 0; idx < json_keypts.size(); ++idx) {
        const auto& json_keypt = json_keypts.at(idx);
        keypts.at(idx) = cv::KeyPoint(json_keypt.at("pt").at(0).get<float>(),
                                      json_keypt.at("pt").at(1).get<float>(),
                                      0,
                                      json_keypt.at("ang").get<float>(),
                                      0,
                                      json_keypt.at("oct").get<unsigned int>(),
                                      -1);
    }
    return keypts;
}

nlohmann::json convert_descriptors_to_json(const cv::Mat& descriptors) {
    if (!is_supported_descriptor_type(descriptors.type())) {
        throw std::runtime_error("Unsupported descriptor cv::Mat type for JSON serialization: "
                                 + std::to_string(descriptors.type()));
    }
    if (descriptors.dims > 2 || (descriptors.rows > 0 && descriptors.cols == 0)) {
        throw std::runtime_error("Invalid descriptor cv::Mat dimensions for JSON serialization");
    }

    if (descriptors.empty()) {
        if (descriptors.type() == CV_8UC1 && (descriptors.cols == 32 || descriptors.cols == 0)) {
            return nlohmann::json::array();
        }
        return nlohmann::json{{"type", descriptors.type()},
                              {"cols", descriptors.cols},
                              {"rows", 0},
                              {"encoding", "base64"},
                              {"data", ""}};
    }

    // Preserve legacy array-of-8-uint32 format for CV_8U, 32-column descriptors
    if (descriptors.type() == CV_8UC1 && descriptors.cols == 32) {
        std::vector<nlohmann::json> json_descriptors(descriptors.rows);
        for (int idx = 0; idx < descriptors.rows; ++idx) {
            const cv::Mat& desc = descriptors.row(idx);
            const auto* bytes = desc.ptr<uint8_t>();
            std::vector<nlohmann::json> numbered_desc(8);
            for (unsigned int j = 0; j < 8; ++j) {
                uint32_t word = 0;
                std::memcpy(&word, bytes + j * sizeof(uint32_t), sizeof(uint32_t));
                numbered_desc.at(j) = word;
            }
            json_descriptors.at(idx) = numbered_desc;
        }
        return json_descriptors;
    }

    const cv::Mat contiguous = descriptors.isContinuous() ? descriptors : descriptors.clone();
    const size_t num_bytes = contiguous.total() * contiguous.elemSize();
    return nlohmann::json{{"type", contiguous.type()},
                          {"cols", contiguous.cols},
                          {"rows", contiguous.rows},
                          {"encoding", "base64"},
                          {"data", base64_encode(contiguous.data, num_bytes)}};
}

cv::Mat convert_json_to_descriptors(const nlohmann::json& json_descriptors) {
    // Legacy format: array of [8 x uint32_t] -> CV_8U, 32 cols
    if (json_descriptors.is_array()) {
        cv::Mat descriptors(static_cast<int>(json_descriptors.size()), 32, CV_8U);
        for (unsigned int idx = 0; idx < json_descriptors.size(); ++idx) {
            const auto& json_descriptor = json_descriptors.at(idx);
            if (!json_descriptor.is_array() || json_descriptor.size() != 8) {
                throw std::runtime_error("Invalid legacy descriptor row in JSON: expected 8 uint32 elements");
            }
            auto* bytes = descriptors.row(idx).ptr<uint8_t>();
            for (unsigned int i = 0; i < 8; ++i) {
                const uint32_t word = json_descriptor.at(i).get<uint32_t>();
                std::memcpy(bytes + i * sizeof(uint32_t), &word, sizeof(uint32_t));
            }
        }
        return descriptors;
    }

    if (!json_descriptors.is_object()) {
        throw std::runtime_error("Invalid descriptor JSON format: expected array or object");
    }

    const int type = json_descriptors.at("type").get<int>();
    const int cols = json_descriptors.at("cols").get<int>();
    const int rows = json_descriptors.at("rows").get<int>();
    const std::string encoding = json_descriptors.at("encoding").get<std::string>();
    const std::string data_str = json_descriptors.at("data").get<std::string>();

    if (!is_supported_descriptor_type(type)) {
        throw std::runtime_error("Unsupported descriptor cv::Mat type in JSON: " + std::to_string(type));
    }
    if (encoding != "base64") {
        throw std::runtime_error("Unsupported descriptor encoding in JSON: " + encoding);
    }
    if (rows < 0 || cols < 0 || (rows > 0 && cols == 0)) {
        throw std::runtime_error("Invalid descriptor dimensions in JSON");
    }
    if (rows == 0) {
        if (!data_str.empty()) {
            throw std::runtime_error("Non-empty descriptor data for zero rows in JSON");
        }
        return cv::Mat(0, cols, type);
    }

    const size_t elem_size = static_cast<size_t>(CV_ELEM_SIZE(type));
    const size_t u_rows = static_cast<size_t>(rows);
    const size_t u_cols = static_cast<size_t>(cols);
    if (u_cols > std::numeric_limits<size_t>::max() / elem_size
        || u_rows > std::numeric_limits<size_t>::max() / (u_cols * elem_size)) {
        throw std::runtime_error("Descriptor byte size overflow in JSON");
    }
    const size_t expected_bytes = u_rows * u_cols * elem_size;

    std::vector<uint8_t> raw;
    if (!base64_decode(data_str, raw)) {
        spdlog::error("Failed to decode descriptor base64 payload (invalid base64 syntax)");
        throw std::runtime_error("Invalid base64 descriptor data in JSON");
    }
    if (raw.size() != expected_bytes) {
        spdlog::error("Descriptor base64 payload size mismatch (decoded={} bytes, expected={} bytes)",
                      raw.size(), expected_bytes);
        throw std::runtime_error("Truncated or oversized descriptor data in JSON");
    }

    cv::Mat descriptors(rows, cols, type);
    std::memcpy(descriptors.data, raw.data(), expected_bytes);
    return descriptors;
}

void assign_keypoints_to_grid(const camera::base* camera, const std::vector<cv::KeyPoint>& undist_keypts,
                              std::vector<std::vector<std::vector<unsigned int>>>& keypt_indices_in_cells,
                              unsigned int num_grid_cols, unsigned int num_grid_rows) {
    double inv_cell_width = static_cast<double>(num_grid_cols) / (camera->img_bounds_.max_x_ - camera->img_bounds_.min_x_);
    double inv_cell_height = static_cast<double>(num_grid_rows) / (camera->img_bounds_.max_y_ - camera->img_bounds_.min_y_);

    // Pre-allocate memory
    const unsigned int num_keypts = undist_keypts.size();
    const unsigned int num_to_reserve = 0.5 * num_keypts / (num_grid_cols * num_grid_rows);
    keypt_indices_in_cells.resize(num_grid_cols);
    for (auto& keypt_indices_in_row : keypt_indices_in_cells) {
        keypt_indices_in_row.resize(num_grid_rows);
        for (auto& keypt_indices_in_cell : keypt_indices_in_row) {
            keypt_indices_in_cell.reserve(num_to_reserve);
        }
    }

    // Calculate cell position and store
    for (unsigned int idx = 0; idx < num_keypts; ++idx) {
        const auto& keypt = undist_keypts.at(idx);
        int cell_idx_x, cell_idx_y;
        if (get_cell_indices(camera, keypt, num_grid_cols, num_grid_rows, inv_cell_width, inv_cell_height, cell_idx_x, cell_idx_y)) {
            keypt_indices_in_cells.at(cell_idx_x).at(cell_idx_y).push_back(idx);
        }
    }
}

auto assign_keypoints_to_grid(const camera::base* camera, const std::vector<cv::KeyPoint>& undist_keypts,
                              unsigned int num_grid_cols, unsigned int num_grid_rows)
    -> std::vector<std::vector<std::vector<unsigned int>>> {
    std::vector<std::vector<std::vector<unsigned int>>> keypt_indices_in_cells;
    assign_keypoints_to_grid(camera, undist_keypts, keypt_indices_in_cells, num_grid_cols, num_grid_rows);
    return keypt_indices_in_cells;
}

std::vector<unsigned int> get_keypoints_in_cell(const camera::base* camera, const data::frame_observation& frm_obs,
                                                const float ref_x, const float ref_y, const float margin,
                                                const int min_level, const int max_level) {
    return get_keypoints_in_cell(camera, frm_obs.undist_keypts_, frm_obs.keypt_indices_in_cells_,
                                 ref_x, ref_y, margin,
                                 frm_obs.num_grid_cols_, frm_obs.num_grid_rows_,
                                 min_level, max_level);
}

std::vector<unsigned int> get_keypoints_in_cell(const camera::base* camera, const std::vector<cv::KeyPoint>& undist_keypts,
                                                const std::vector<std::vector<std::vector<unsigned int>>>& keypt_indices_in_cells,
                                                const float ref_x, const float ref_y, const float margin,
                                                const unsigned int num_grid_cols, const unsigned int num_grid_rows,
                                                const int min_level, const int max_level) {
    double inv_cell_width = static_cast<double>(num_grid_cols) / (camera->img_bounds_.max_x_ - camera->img_bounds_.min_x_);
    double inv_cell_height = static_cast<double>(num_grid_rows) / (camera->img_bounds_.max_y_ - camera->img_bounds_.min_y_);

    std::vector<unsigned int> indices;

    const int min_cell_idx_x = std::max(0, cvFloor((ref_x - camera->img_bounds_.min_x_ - margin) * inv_cell_width));
    if (static_cast<int>(num_grid_cols) <= min_cell_idx_x) {
        return indices;
    }

    const int max_cell_idx_x = std::min(static_cast<int>(num_grid_cols - 1), cvCeil((ref_x - camera->img_bounds_.min_x_ + margin) * inv_cell_width));
    if (max_cell_idx_x < 0) {
        return indices;
    }

    const int min_cell_idx_y = std::max(0, cvFloor((ref_y - camera->img_bounds_.min_y_ - margin) * inv_cell_height));
    if (static_cast<int>(num_grid_rows) <= min_cell_idx_y) {
        return indices;
    }

    const int max_cell_idx_y = std::min(static_cast<int>(num_grid_rows - 1), cvCeil((ref_y - camera->img_bounds_.min_y_ + margin) * inv_cell_height));
    if (max_cell_idx_y < 0) {
        return indices;
    }

    indices.reserve(undist_keypts.size());

    const bool check_min_level = 0 <= min_level;
    const bool check_max_level = 0 <= max_level;

    for (int cell_idx_x = min_cell_idx_x; cell_idx_x <= max_cell_idx_x; ++cell_idx_x) {
        for (int cell_idx_y = min_cell_idx_y; cell_idx_y <= max_cell_idx_y; ++cell_idx_y) {
            const auto& keypt_indices_in_cell = keypt_indices_in_cells.at(cell_idx_x).at(cell_idx_y);
            if (keypt_indices_in_cell.empty()) {
                continue;
            }

            for (unsigned int idx : keypt_indices_in_cell) {
                const auto& undist_keypt = undist_keypts.at(idx);

                if (check_min_level && undist_keypt.octave < min_level) {
                    continue;
                }
                if (check_max_level && max_level < undist_keypt.octave) {
                    continue;
                }

                const float dist_x = undist_keypt.pt.x - ref_x;
                const float dist_y = undist_keypt.pt.y - ref_y;

                if (std::abs(dist_x) < margin && std::abs(dist_y) < margin) {
                    indices.push_back(idx);
                }
            }
        }
    }

    return indices;
}

Vec3_t triangulate_stereo(const camera::base* camera,
                          const Mat33_t& rot_wc,
                          const Vec3_t& trans_wc,
                          const frame_observation& frm_obs,
                          const unsigned int idx) {
    assert(camera->setup_type_ != camera::setup_type_t::Monocular);

    switch (camera->model_type_) {
        case camera::model_type_t::Perspective: {
            auto perspective_camera = static_cast<const camera::perspective*>(camera);

            const float depth = frm_obs.depths_.empty() ? -1.0f : frm_obs.depths_.at(idx);
            if (0.0 < depth) {
                const float x = frm_obs.undist_keypts_.at(idx).pt.x;
                const float y = frm_obs.undist_keypts_.at(idx).pt.y;
                const float unproj_x = (x - perspective_camera->cx_) * depth * perspective_camera->fx_inv_;
                const float unproj_y = (y - perspective_camera->cy_) * depth * perspective_camera->fy_inv_;
                const Vec3_t pos_c{unproj_x, unproj_y, depth};

                // Convert from camera coordinates to world coordinates
                return rot_wc * pos_c + trans_wc;
            }
            else {
                return Vec3_t::Zero();
            }
        }
        case camera::model_type_t::Fisheye: {
            auto fisheye_camera = static_cast<const camera::fisheye*>(camera);

            const float depth = frm_obs.depths_.empty() ? -1.0f : frm_obs.depths_.at(idx);
            if (0.0 < depth) {
                const float x = frm_obs.undist_keypts_.at(idx).pt.x;
                const float y = frm_obs.undist_keypts_.at(idx).pt.y;
                const float unproj_x = (x - fisheye_camera->cx_) * depth * fisheye_camera->fx_inv_;
                const float unproj_y = (y - fisheye_camera->cy_) * depth * fisheye_camera->fy_inv_;
                const Vec3_t pos_c{unproj_x, unproj_y, depth};

                // Convert from camera coordinates to world coordinates
                return rot_wc * pos_c + trans_wc;
            }
            else {
                return Vec3_t::Zero();
            }
        }
        case camera::model_type_t::Equirectangular: {
            throw std::runtime_error("Not implemented: Stereo or RGBD of equirectangular camera model");
        }
        case camera::model_type_t::RadialDivision: {
            auto radial_division_camera = static_cast<const camera::radial_division*>(camera);

            const float depth = frm_obs.depths_.empty() ? -1.0f : frm_obs.depths_.at(idx);
            if (0.0 < depth) {
                const float x = frm_obs.undist_keypts_.at(idx).pt.x;
                const float y = frm_obs.undist_keypts_.at(idx).pt.y;
                const float unproj_x = (x - radial_division_camera->cx_) * depth * radial_division_camera->fx_inv_;
                const float unproj_y = (y - radial_division_camera->cy_) * depth * radial_division_camera->fy_inv_;
                const Vec3_t pos_c{unproj_x, unproj_y, depth};

                // Convert from camera coordinates to world coordinates
                return rot_wc * pos_c + trans_wc;
            }
            else {
                return Vec3_t::Zero();
            }
        }
    }

    return Vec3_t::Zero();
}

} // namespace data
} // namespace stella_vslam
