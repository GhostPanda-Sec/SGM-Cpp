#pragma once

#include <algorithm>
#include <concepts>
#include <cstddef>
#include <format>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <ranges>
#include <span>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace sgm {

template<typename T>
concept Numeric = std::is_arithmetic_v<T>;

class ImageException : public std::runtime_error {
public:
    explicit ImageException(const std::string& msg) : std::runtime_error(msg) {}
};

template<Numeric T = uint8_t>
class Image {
public:
    using value_type = T;
    using size_type = std::size_t;

private:
    size_type width_;
    size_type height_;
    size_type channels_;
    std::vector<T> data_;

public:
    Image() noexcept : width_(0), height_(0), channels_(0), data_() {}

    Image(size_type width, size_type height, size_type channels = 1)
        : width_(width), height_(height), channels_(channels), data_(width * height * channels) {
        if (width > 0 && height > 0 && channels > 0 && data_.size() != width * height * channels) {
            throw ImageException("Failed to allocate image memory");
        }
    }

    Image(size_type width, size_type height, size_type channels, T init_val)
        : width_(width), height_(height), channels_(channels), 
          data_(width * height * channels, init_val) {
        if (width > 0 && height > 0 && channels > 0 && data_.size() != width * height * channels) {
            throw ImageException("Failed to allocate image memory");
        }
    }

    [[nodiscard]] constexpr size_type width() const noexcept { return width_; }
    [[nodiscard]] constexpr size_type height() const noexcept { return height_; }
    [[nodiscard]] constexpr size_type channels() const noexcept { return channels_; }
    [[nodiscard]] constexpr size_type size() const noexcept { return data_.size(); }
    [[nodiscard]] constexpr bool empty() const noexcept { return data_.empty(); }
    [[nodiscard]] constexpr size_type pitch() const noexcept { return width_ * channels_; }

    [[nodiscard]] T& operator()(size_type x, size_type y, size_type c = 0) {
        if (x >= width_ || y >= height_ || c >= channels_) {
            throw ImageException(std::format("Index out of bounds: ({}, {}, {}), image size: {}x{}x{}",
                                              x, y, c, width_, height_, channels_));
        }
        return data_[(y * width_ + x) * channels_ + c];
    }

    [[nodiscard]] const T& operator()(size_type x, size_type y, size_type c = 0) const {
        if (x >= width_ || y >= height_ || c >= channels_) {
            throw ImageException(std::format("Index out of bounds: ({}, {}, {}), image size: {}x{}x{}",
                                              x, y, c, width_, height_, channels_));
        }
        return data_[(y * width_ + x) * channels_ + c];
    }

    [[nodiscard]] T& at(size_type idx) {
        if (idx >= data_.size()) {
            throw ImageException("Linear index out of bounds");
        }
        return data_[idx];
    }

    [[nodiscard]] const T& at(size_type idx) const {
        if (idx >= data_.size()) {
            throw ImageException("Linear index out of bounds");
        }
        return data_[idx];
    }

    [[nodiscard]] T* data() noexcept { return data_.data(); }
    [[nodiscard]] const T* data() const noexcept { return data_.data(); }

    [[nodiscard]] std::span<T> row(size_type y) {
        if (y >= height_) {
            throw ImageException("Row index out of bounds");
        }
        return std::span<T>(data_.data() + y * width_ * channels_, width_ * channels_);
    }

    [[nodiscard]] std::span<const T> row(size_type y) const {
        if (y >= height_) {
            throw ImageException("Row index out of bounds");
        }
        return std::span<const T>(data_.data() + y * width_ * channels_, width_ * channels_);
    }

    void fill(T value) {
        std::ranges::fill(data_, value);
    }

    [[nodiscard]] Image<T> clone() const {
        Image<T> copy(width_, height_, channels_);
        std::ranges::copy(data_, copy.data_.begin());
        return copy;
    }

    template<typename U>
    [[nodiscard]] Image<U> convertTo() const {
        Image<U> result(width_, height_, channels_);
        for (size_type i = 0; i < data_.size(); ++i) {
            result.at(i) = static_cast<U>(data_[i]);
        }
        return result;
    }

    [[nodiscard]] Image<T> crop(size_type x, size_type y, size_type w, size_type h) const {
        if (x + w > width_ || y + h > height_) {
            throw ImageException("Crop region out of bounds");
        }
        Image<T> result(w, h, channels_);
        for (size_type j = 0; j < h; ++j) {
            for (size_type i = 0; i < w; ++i) {
                for (size_type c = 0; c < channels_; ++c) {
                    result(i, j, c) = (*this)(x + i, y + j, c);
                }
            }
        }
        return result;
    }

    [[nodiscard]] bool isSameSize(const Image& other) const noexcept {
        return width_ == other.width_ && height_ == other.height_ && channels_ == other.channels_;
    }

    void apply(std::invocable<T> auto&& func) {
        std::ranges::for_each(data_, [&](T& val) { val = static_cast<T>(func(val)); });
    }

    [[nodiscard]] T min() const {
        if (data_.empty()) throw ImageException("Cannot find min of empty image");
        return *std::ranges::min_element(data_);
    }

    [[nodiscard]] T max() const {
        if (data_.empty()) throw ImageException("Cannot find max of empty image");
        return *std::ranges::max_element(data_);
    }

    [[nodiscard]] double mean() const {
        if (data_.empty()) throw ImageException("Cannot compute mean of empty image");
        double sum = 0.0;
        for (const auto& val : data_) {
            sum += static_cast<double>(val);
        }
        return sum / data_.size();
    }
};

using GrayImage = Image<uint8_t>;
using FloatImage = Image<float>;

inline GrayImage createTestPattern(size_t width, size_t height) {
    GrayImage img(width, height, 1);
    for (size_t y = 0; y < height; ++y) {
        for (size_t x = 0; x < width; ++x) {
            uint8_t val = static_cast<uint8_t>((x * 255 / width + y * 255 / height) / 2);
            img(x, y) = val;
        }
    }
    return img;
}

inline std::pair<GrayImage, GrayImage> createStereoPair(size_t width, size_t height, int max_disparity) {
    GrayImage left = createTestPattern(width, height);
    GrayImage right(width, height, 1);
    
    for (size_t y = 0; y < height; ++y) {
        for (size_t x = 0; x < width; ++x) {
            int src_x = static_cast<int>(x) - max_disparity / 2;
            if (src_x >= 0 && src_x < static_cast<int>(width)) {
                right(x, y) = left(static_cast<size_t>(src_x), y);
            } else {
                right(x, y) = 0;
            }
        }
    }
    
    return {left, right};
}

} // namespace sgm
