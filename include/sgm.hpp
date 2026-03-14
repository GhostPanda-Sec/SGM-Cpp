#pragma once

#include "image.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <format>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <vector>

namespace sgm {

struct SGMOptions {
    int max_disparity = 64;
    int p1 = 10;
    int p2 = 120;
    int uniqueness_ratio = 10;
    int window_size = 3;
    bool use_subpixel_refinement = true;
    bool left_right_consistency = true;
    int consistency_threshold = 1;
};

struct SGMResult {
    Image<int16_t> disparity;
    Image<float> confidence;
    std::chrono::milliseconds duration;
    size_t num_invalid_pixels;
};

class SemiGlobalMatching {
public:
    explicit SemiGlobalMatching(const SGMOptions& options = {}) : options_(options) {
        validateOptions();
    }

    [[nodiscard]] SGMResult compute(const GrayImage& left, const GrayImage& right) {
        auto start_time = std::chrono::steady_clock::now();
        
        if (!left.isSameSize(right)) {
            throw ImageException("Left and right images must have the same size");
        }
        
        const size_t width = left.width();
        const size_t height = left.height();
        const int max_disp = options_.max_disparity;
        
        auto cost_volume = computeCostVolume(left, right);
        auto aggregated_cost = aggregateCost(cost_volume, width, height, max_disp);
        auto disparity = winnerTakesAll(aggregated_cost, width, height, max_disp);
        
        if (options_.left_right_consistency) {
            auto right_cost = computeCostVolume(right, left);
            auto right_aggregated = aggregateCost(right_cost, width, height, max_disp);
            auto right_disparity = winnerTakesAll(right_aggregated, width, height, max_disp);
            
            applyLeftRightConsistency(disparity, right_disparity);
        }
        
        if (options_.use_subpixel_refinement) {
            applySubpixelRefinement(disparity, aggregated_cost, width, height, max_disp);
        }
        
        auto confidence = computeConfidence(aggregated_cost, disparity, width, height, max_disp);
        
        size_t invalid_count = 0;
        for (size_t y = 0; y < height; ++y) {
            for (size_t x = 0; x < width; ++x) {
                if (disparity(x, y) < 0) {
                    ++invalid_count;
                }
            }
        }
        
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_time);
        
        return {.disparity = std::move(disparity), 
                .confidence = std::move(confidence),
                .duration = duration,
                .num_invalid_pixels = invalid_count};
    }

    void setOptions(const SGMOptions& options) {
        options_ = options;
        validateOptions();
    }

private:
    SGMOptions options_;
    
    static constexpr int NUM_DIRECTIONS = 8;
    static constexpr std::array<std::pair<int, int>, NUM_DIRECTIONS> DIRECTIONS = {{
        {0, 1}, {0, -1}, {1, 0}, {-1, 0},
        {1, 1}, {-1, -1}, {1, -1}, {-1, 1}
    }};

    void validateOptions() const {
        if (options_.max_disparity <= 0) {
            throw ImageException("max_disparity must be positive");
        }
        if (options_.p1 < 0 || options_.p2 < 0) {
            throw ImageException("P1 and P2 must be non-negative");
        }
        if (options_.p1 >= options_.p2) {
            throw ImageException("P1 must be less than P2");
        }
    }

    [[nodiscard]] std::vector<std::vector<uint16_t>> computeCostVolume(
        const GrayImage& left, const GrayImage& right) const {
        
        const size_t width = left.width();
        const size_t height = left.height();
        const int max_disp = options_.max_disparity;
        const int win_size = options_.window_size;
        const int half_win = win_size / 2;
        
        std::vector<std::vector<uint16_t>> cost_volume(
            width * height, std::vector<uint16_t>(max_disp, 0));
        
        for (size_t y = half_win; y < height - half_win; ++y) {
            for (size_t x = half_win; x < width - half_win; ++x) {
                for (int d = 0; d < max_disp; ++d) {
                    int xr = static_cast<int>(x) - d;
                    if (xr < half_win || xr >= static_cast<int>(width) - half_win) {
                        cost_volume[y * width + x][d] = 255 * win_size * win_size;
                        continue;
                    }
                    
                    uint32_t sad = 0;
                    for (int wy = -half_win; wy <= half_win; ++wy) {
                        for (int wx = -half_win; wx <= half_win; ++wx) {
                            int diff = static_cast<int>(left(x + wx, y + wy)) - 
                                       static_cast<int>(right(xr + wx, y + wy));
                            sad += static_cast<uint32_t>(std::abs(diff));
                        }
                    }
                    cost_volume[y * width + x][d] = static_cast<uint16_t>(
                        std::min(sad, static_cast<uint32_t>(65535)));
                }
            }
        }
        
        return cost_volume;
    }

    [[nodiscard]] std::vector<std::vector<uint16_t>> aggregateCost(
        const std::vector<std::vector<uint16_t>>& cost_volume,
        size_t width, size_t height, int max_disp) const {
        
        std::vector<std::vector<uint16_t>> aggregated(
            width * height, std::vector<uint16_t>(max_disp, 0));
        
        for (const auto& [dx, dy] : DIRECTIONS) {
            auto path_cost = computePathCost(cost_volume, width, height, max_disp, dx, dy);
            
            for (size_t i = 0; i < width * height; ++i) {
                for (int d = 0; d < max_disp; ++d) {
                    aggregated[i][d] += path_cost[i][d];
                }
            }
        }
        
        return aggregated;
    }

    [[nodiscard]] std::vector<std::vector<uint16_t>> computePathCost(
        const std::vector<std::vector<uint16_t>>& cost_volume,
        size_t width, size_t height, int max_disp, int dx, int dy) const {
        
        std::vector<std::vector<uint16_t>> path_cost(
            width * height, std::vector<uint16_t>(max_disp, 0));
        
        int x_start = (dx > 0) ? 0 : static_cast<int>(width) - 1;
        int x_end = (dx > 0) ? static_cast<int>(width) : -1;
        int y_start = (dy > 0) ? 0 : static_cast<int>(height) - 1;
        int y_end = (dy > 0) ? static_cast<int>(height) : -1;
        
        for (int y = y_start; y != y_end; y += (dy > 0) ? 1 : -1) {
            for (int x = x_start; x != x_end; x += (dx > 0) ? 1 : -1) {
                size_t idx = y * width + x;
                
                int x_prev = x - dx;
                int y_prev = y - dy;
                
                if (x_prev < 0 || x_prev >= static_cast<int>(width) ||
                    y_prev < 0 || y_prev >= static_cast<int>(height)) {
                    for (int d = 0; d < max_disp; ++d) {
                        path_cost[idx][d] = cost_volume[idx][d];
                    }
                    continue;
                }
                
                size_t prev_idx = y_prev * width + x_prev;
                auto& prev_cost = path_cost[prev_idx];
                
                uint16_t min_prev_cost = *std::ranges::min_element(prev_cost);
                
                for (int d = 0; d < max_disp; ++d) {
                    uint16_t cost_same = prev_cost[d];
                    uint16_t cost_minus = (d > 0) ? prev_cost[d - 1] + options_.p1 : 
                                                    std::numeric_limits<uint16_t>::max();
                    uint16_t cost_plus = (d < max_disp - 1) ? prev_cost[d + 1] + options_.p1 : 
                                                               std::numeric_limits<uint16_t>::max();
                    uint16_t cost_min = min_prev_cost + options_.p2;
                    
                    uint16_t min_cost = std::min({cost_same, cost_minus, cost_plus, cost_min});
                    
                    path_cost[idx][d] = cost_volume[idx][d] + min_cost - min_prev_cost;
                }
            }
        }
        
        return path_cost;
    }

    [[nodiscard]] Image<int16_t> winnerTakesAll(
        const std::vector<std::vector<uint16_t>>& aggregated_cost,
        size_t width, size_t height, int max_disp) const {
        
        Image<int16_t> disparity(width, height, 1);
        
        for (size_t y = 0; y < height; ++y) {
            for (size_t x = 0; x < width; ++x) {
                size_t idx = y * width + x;
                const auto& costs = aggregated_cost[idx];
                
                auto min_it = std::ranges::min_element(costs);
                int best_d = static_cast<int>(std::distance(costs.begin(), min_it));
                uint16_t min_cost = *min_it;
                
                bool unique = true;
                for (int d = 0; d < max_disp; ++d) {
                    if (d != best_d && costs[d] * 100 < min_cost * (100 + options_.uniqueness_ratio)) {
                        unique = false;
                        break;
                    }
                }
                
                disparity(x, y) = unique ? static_cast<int16_t>(best_d) : -1;
            }
        }
        
        return disparity;
    }

    void applyLeftRightConsistency(Image<int16_t>& left_disp, 
                                    const Image<int16_t>& right_disp) const {
        const size_t width = left_disp.width();
        const size_t height = left_disp.height();
        
        for (size_t y = 0; y < height; ++y) {
            for (size_t x = 0; x < width; ++x) {
                int16_t d = left_disp(x, y);
                if (d < 0) continue;
                
                int xr = static_cast<int>(x) - d;
                if (xr < 0 || xr >= static_cast<int>(width)) {
                    left_disp(x, y) = -1;
                    continue;
                }
                
                int16_t dr = right_disp(xr, y);
                if (dr < 0 || std::abs(d - dr) > options_.consistency_threshold) {
                    left_disp(x, y) = -1;
                }
            }
        }
    }

    void applySubpixelRefinement(Image<int16_t>& disparity,
                                  const std::vector<std::vector<uint16_t>>& aggregated_cost,
                                  size_t width, size_t height, int max_disp) const {
        
        for (size_t y = 0; y < height; ++y) {
            for (size_t x = 0; x < width; ++x) {
                int16_t d = disparity(x, y);
                if (d < 0 || d <= 0 || d >= max_disp - 1) continue;
                
                size_t idx = y * width + x;
                const auto& costs = aggregated_cost[idx];
                
                float c0 = static_cast<float>(costs[d]);
                float c_minus = static_cast<float>(costs[d - 1]);
                float c_plus = static_cast<float>(costs[d + 1]);
                
                float denom = c_minus + c_plus - 2.0f * c0;
                if (std::abs(denom) > 1e-5f) {
                    float delta = (c_minus - c_plus) / (2.0f * denom);
                    disparity(x, y) = static_cast<int16_t>(d * 16 + static_cast<int>(delta * 16));
                }
            }
        }
    }

    [[nodiscard]] Image<float> computeConfidence(
        const std::vector<std::vector<uint16_t>>& aggregated_cost,
        const Image<int16_t>& disparity, size_t width, size_t height, int max_disp) const {
        
        Image<float> confidence(width, height, 1);
        
        for (size_t y = 0; y < height; ++y) {
            for (size_t x = 0; x < width; ++x) {
                int16_t d = disparity(x, y);
                if (d < 0) {
                    confidence(x, y) = 0.0f;
                    continue;
                }
                
                size_t idx = y * width + x;
                const auto& costs = aggregated_cost[idx];
                
                int d_int = d / 16;
                uint16_t min_cost = costs[d_int];
                
                uint16_t second_min = std::numeric_limits<uint16_t>::max();
                for (int i = 0; i < max_disp; ++i) {
                    if (i != d_int && costs[i] < second_min) {
                        second_min = costs[i];
                    }
                }
                
                if (second_min > min_cost) {
                    confidence(x, y) = 1.0f - static_cast<float>(min_cost) / static_cast<float>(second_min);
                } else {
                    confidence(x, y) = 0.0f;
                }
            }
        }
        
        return confidence;
    }
};

inline Image<uint8_t> normalizeDisparity(const Image<int16_t>& disparity, int max_disp) {
    const size_t width = disparity.width();
    const size_t height = disparity.height();
    Image<uint8_t> normalized(width, height, 1);
    
    for (size_t y = 0; y < height; ++y) {
        for (size_t x = 0; x < width; ++x) {
            int16_t d = disparity(x, y);
            if (d < 0) {
                normalized(x, y) = 0;
            } else {
                int d_int = d / 16;
                normalized(x, y) = static_cast<uint8_t>(d_int * 255 / max_disp);
            }
        }
    }
    
    return normalized;
}

} // namespace sgm
