#include "sgm.hpp"
#include <iostream>
#include <format>
#include <random>

using namespace sgm;

void printUsage(const char* program_name) {
    std::cout << std::format("Usage: {} [options]\n", program_name);
    std::cout << "Options:\n";
    std::cout << "  --demo          Run demo with synthetic stereo pair\n";
    std::cout << "  --test          Run unit tests\n";
    std::cout << "  --help          Show this help message\n";
}

int runDemo() {
    std::cout << "=== Semi-Global Matching (SGM) Stereo Demo ===\n\n";
    
    const size_t width = 320;
    const size_t height = 240;
    const int max_disparity = 64;
    
    std::cout << std::format("Creating synthetic stereo pair ({}x{})...\n", width, height);
    
    auto [left, right] = createStereoPair(width, height, max_disparity);
    
    std::cout << std::format("Left image size: {}x{}\n", left.width(), left.height());
    std::cout << std::format("Right image size: {}x{}\n", right.width(), right.height());
    
    SGMOptions options;
    options.max_disparity = max_disparity;
    options.p1 = 10;
    options.p2 = 120;
    options.uniqueness_ratio = 10;
    options.window_size = 3;
    options.use_subpixel_refinement = true;
    options.left_right_consistency = true;
    
    std::cout << "\nSGM Configuration:\n";
    std::cout << std::format("  Max Disparity: {}\n", options.max_disparity);
    std::cout << std::format("  P1: {}\n", options.p1);
    std::cout << std::format("  P2: {}\n", options.p2);
    std::cout << std::format("  Uniqueness Ratio: {}\n", options.uniqueness_ratio);
    std::cout << std::format("  Window Size: {}\n", options.window_size);
    std::cout << std::format("  Subpixel Refinement: {}\n", options.use_subpixel_refinement ? "Yes" : "No");
    std::cout << std::format("  Left-Right Consistency: {}\n", options.left_right_consistency ? "Yes" : "No");
    
    std::cout << "\nRunning SGM stereo matching...\n";
    
    SemiGlobalMatching sgm(options);
    auto result = sgm.compute(left, right);
    
    std::cout << "\n=== Results ===\n";
    std::cout << std::format("Processing time: {} ms\n", result.duration.count());
    std::cout << std::format("Invalid pixels: {} ({:.2f}%)\n", 
                              result.num_invalid_pixels,
                              100.0 * result.num_invalid_pixels / (width * height));
    
    auto normalized = normalizeDisparity(result.disparity, max_disparity);
    
    double avg_disparity = 0.0;
    double avg_confidence = 0.0;
    int valid_pixels = 0;
    
    for (size_t y = 0; y < height; ++y) {
        for (size_t x = 0; x < width; ++x) {
            if (result.disparity(x, y) >= 0) {
                avg_disparity += result.disparity(x, y) / 16.0;
                avg_confidence += result.confidence(x, y);
                ++valid_pixels;
            }
        }
    }
    
    if (valid_pixels > 0) {
        avg_disparity /= valid_pixels;
        avg_confidence /= valid_pixels;
    }
    
    std::cout << std::format("Average disparity: {:.2f} pixels\n", avg_disparity);
    std::cout << std::format("Average confidence: {:.2f}\n", avg_confidence);
    
    int expected_disparity = max_disparity / 2;
    double error = std::abs(avg_disparity - expected_disparity);
    std::cout << std::format("Expected disparity: {} pixels\n", expected_disparity);
    std::cout << std::format("Disparity error: {:.2f} pixels\n", error);
    
    return 0;
}

int runTests();

int main(int argc, char* argv[]) {
    if (argc < 2) {
        printUsage(argv[0]);
        return 1;
    }
    
    std::string arg = argv[1];
    
    if (arg == "--demo") {
        return runDemo();
    } else if (arg == "--test") {
        return runTests();
    } else if (arg == "--help") {
        printUsage(argv[0]);
        return 0;
    } else {
        std::cerr << std::format("Unknown option: {}\n", arg);
        printUsage(argv[0]);
        return 1;
    }
}

int runTests() {
    std::cout << "=== Running Unit Tests ===\n\n";
    
    int passed = 0;
    int failed = 0;
    
    auto test = [&](const char* name, auto&& func) {
        std::cout << std::format("Test: {} ... ", name);
        try {
            if (func()) {
                std::cout << "PASSED\n";
                ++passed;
            } else {
                std::cout << "FAILED\n";
                ++failed;
            }
        } catch (const std::exception& e) {
            std::cout << std::format("FAILED (exception: {})\n", e.what());
            ++failed;
        }
    };
    
    test("Image construction", []() {
        GrayImage img(100, 100, 1);
        return img.width() == 100 && img.height() == 100 && img.channels() == 1;
    });
    
    test("Image pixel access", []() {
        GrayImage img(10, 10, 1);
        img(5, 5) = 128;
        return img(5, 5) == 128;
    });
    
    test("Image fill", []() {
        GrayImage img(10, 10, 1);
        img.fill(50);
        return img(0, 0) == 50 && img(5, 5) == 50 && img(9, 9) == 50;
    });
    
    test("Image clone", []() {
        GrayImage img(10, 10, 1);
        img(5, 5) = 100;
        auto copy = img.clone();
        return copy(5, 5) == 100;
    });
    
    test("Image same size check", []() {
        GrayImage img1(100, 100, 1);
        GrayImage img2(100, 100, 1);
        GrayImage img3(50, 50, 1);
        return img1.isSameSize(img2) && !img1.isSameSize(img3);
    });
    
    test("Image min/max/mean", []() {
        GrayImage img(10, 10, 1);
        img.fill(100);
        img(5, 5) = 200;
        img(3, 3) = 50;
        // 98 pixels at 100, 1 at 200, 1 at 50
        // mean = (98*100 + 200 + 50) / 100 = 10050 / 100 = 100.5
        return img.min() == 50 && img.max() == 200 && std::abs(img.mean() - 100.5) < 0.1;
    });
    
    test("Test pattern generation", []() {
        auto img = createTestPattern(100, 100);
        return img.width() == 100 && img.height() == 100 && 
               img(0, 0) == 0 && img(99, 99) > 0;
    });
    
    test("Stereo pair generation", []() {
        auto [left, right] = createStereoPair(100, 100, 32);
        // With disparity 16, right(x, y) = left(x - 16, y)
        // So right(50, 50) should equal left(34, 50)
        return left.isSameSize(right) && left(34, 50) == right(50, 50);
    });
    
    test("SGM options validation", []() {
        try {
            SGMOptions bad_options;
            bad_options.p1 = 100;
            bad_options.p2 = 50;
            SemiGlobalMatching sgm(bad_options);
            return false;
        } catch (const ImageException&) {
            return true;
        }
    });
    
    test("SGM basic computation", []() {
        auto [left, right] = createStereoPair(64, 48, 16);
        
        SGMOptions options;
        options.max_disparity = 16;
        options.p1 = 5;
        options.p2 = 50;
        options.window_size = 3;
        options.left_right_consistency = false;
        options.use_subpixel_refinement = false;
        
        SemiGlobalMatching sgm(options);
        auto result = sgm.compute(left, right);
        
        return result.disparity.width() == 64 && result.disparity.height() == 48;
    });
    
    test("SGM disparity range", []() {
        auto [left, right] = createStereoPair(64, 48, 16);
        
        SGMOptions options;
        options.max_disparity = 16;
        options.left_right_consistency = false;
        options.use_subpixel_refinement = false;
        
        SemiGlobalMatching sgm(options);
        auto result = sgm.compute(left, right);
        
        int min_disp = 1000, max_disp = -1;
        for (size_t y = 0; y < result.disparity.height(); ++y) {
            for (size_t x = 0; x < result.disparity.width(); ++x) {
                int16_t d = result.disparity(x, y);
                if (d >= 0) {
                    min_disp = std::min(min_disp, static_cast<int>(d));
                    max_disp = std::max(max_disp, static_cast<int>(d));
                }
            }
        }
        
        return max_disp >= 0 && max_disp < 16;
    });
    
    test("SGM with left-right consistency", []() {
        auto [left, right] = createStereoPair(64, 48, 16);
        
        SGMOptions options;
        options.max_disparity = 16;
        options.left_right_consistency = true;
        options.use_subpixel_refinement = false;
        
        SemiGlobalMatching sgm(options);
        auto result = sgm.compute(left, right);
        
        return result.disparity.width() == 64;
    });
    
    test("Disparity normalization", []() {
        Image<int16_t> disp(10, 10, 1);
        disp.fill(8 * 16);
        disp(5, 5) = -1;
        
        auto normalized = normalizeDisparity(disp, 16);
        
        return normalized(0, 0) == 127 && normalized(5, 5) == 0;
    });
    
    test("Image convertTo", []() {
        GrayImage img(10, 10, 1);
        img.fill(128);
        auto float_img = img.convertTo<float>();
        return std::abs(float_img(0, 0) - 128.0f) < 0.01f;
    });
    
    std::cout << std::format("\n=== Test Summary ===\n");
    std::cout << std::format("Passed: {}\n", passed);
    std::cout << std::format("Failed: {}\n", failed);
    std::cout << std::format("Total: {}\n", passed + failed);
    
    return failed == 0 ? 0 : 1;
}
