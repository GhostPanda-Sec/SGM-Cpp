# Semi-Global Matching (SGM) Stereo Vision

## 中文

### 简介

本项目实现了一个高性能的**半全局匹配（Semi-Global Matching, SGM）**立体视觉算法。这是自动驾驶、机器人导航和三维重建领域的核心立体匹配算法。

### 算法原理

SGM算法由Heiko Hirschmüller于2005年提出，通过沿多个方向进行一维路径优化来近似全局优化：

**能量函数：**
```
E(D) = Σ C(p, D_p) + Σ P1[T[|D_p - D_q| = 1]] + Σ P2[T[|D_p - D_q| > 1]]
```

其中：
- `C(p, D_p)` 是像素p在视差D_p下的匹配代价
- `P1` 是视差变化为1的惩罚项
- `P2` 是视差变化大于1的惩罚项
- `T[]` 是条件为真时返回1，否则返回0

**路径代价聚合：**
沿8个方向（水平、垂直、对角线）进行一维动态规划：
```
L_r(p, d) = C(p, d) + min(
    L_r(p-r, d),
    L_r(p-r, d-1) + P1,
    L_r(p-r, d+1) + P1,
    min_k L_r(p-r, k) + P2
) - min_k L_r(p-r, k)
```

### C++23特性应用

- **std::format**: 格式化输出
- **std::ranges**: 数据处理和算法（min_element, fill等）
- **std::span**: 安全的图像行访问
- **Concepts**: 模板约束（Numeric概念）
- **Structured bindings**: 多返回值解构
- **Designated initializers**: 结构体初始化
- **[[nodiscard]]**: 强制处理返回值
- **std::expected** (预留): 错误处理

### 项目结构

```
SGM_Stereo/
├── include/
│   ├── image.hpp           # 图像处理库
│   └── sgm.hpp             # SGM算法核心
├── src/
│   └── main.cpp            # 主程序和测试
├── LICENSE                 # MIT许可证
└── README.md              # 本文件
```

### 编译与运行

**要求：**
- GCC 13+ 或 Clang 16+
- 支持C++23标准

**编译命令：**
```bash
g++ -std=c++23 -Wall -Wextra -pedantic -O3 \
    -I include \
    src/main.cpp \
    -o sgm_stereo
```

**运行测试：**
```bash
./sgm_stereo --test
```

**运行演示：**
```bash
./sgm_stereo --demo
```

### 实现细节

1. **匹配代价计算**: 使用SAD（绝对差之和）在3x3窗口内计算
2. **8方向聚合**: 沿8个方向进行路径代价聚合
3. **唯一性约束**: 确保最佳匹配显著优于次佳匹配
4. **左右一致性检查**: 消除遮挡区域的错误匹配
5. **亚像素精化**: 使用抛物线插值提高视差精度到1/16像素
6. **置信度图**: 基于最佳和次佳匹配代价计算置信度

### 参数说明

- `max_disparity`: 最大视差搜索范围（默认64）
- `p1`: 视差变化为1的惩罚项（默认10）
- `p2`: 视差变化大于1的惩罚项（默认120）
- `uniqueness_ratio`: 唯一性约束比例（默认10）
- `window_size`: 匹配窗口大小（默认3）
- `use_subpixel_refinement`: 是否启用亚像素精化
- `left_right_consistency`: 是否启用左右一致性检查

### 致谢

- SGM算法由Heiko Hirschmüller于2005年提出
- 论文: "Accurate and Efficient Stereo Processing by Semi-Global Matching and Mutual Information"
- 广泛应用于自动驾驶（如Mercedes-Benz、BMW）和机器人领域

---

## English

### Introduction

This project implements a high-performance **Semi-Global Matching (SGM)** stereo vision algorithm. This is a core stereo matching algorithm in autonomous driving, robot navigation, and 3D reconstruction.

### Algorithm Theory

The SGM algorithm was proposed by Heiko Hirschmüller in 2005, approximating global optimization through 1D path optimization along multiple directions:

**Energy Function:**
```
E(D) = Σ C(p, D_p) + Σ P1[T[|D_p - D_q| = 1]] + Σ P2[T[|D_p - D_q| > 1]]
```

Where:
- `C(p, D_p)` is the matching cost for pixel p at disparity D_p
- `P1` is the penalty for disparity change of 1
- `P2` is the penalty for disparity change greater than 1
- `T[]` returns 1 if condition is true, 0 otherwise

**Path Cost Aggregation:**
1D dynamic programming along 8 directions (horizontal, vertical, diagonal):
```
L_r(p, d) = C(p, d) + min(
    L_r(p-r, d),
    L_r(p-r, d-1) + P1,
    L_r(p-r, d+1) + P1,
    min_k L_r(p-r, k) + P2
) - min_k L_r(p-r, k)
```

### C++23 Features

- **std::format**: Formatted output
- **std::ranges**: Data processing and algorithms (min_element, fill, etc.)
- **std::span**: Safe image row access
- **Concepts**: Template constraints (Numeric concept)
- **Structured bindings**: Multi-return value destructuring
- **Designated initializers**: Struct initialization
- **[[nodiscard]]**: Enforce return value handling
- **std::expected** (reserved): Error handling

### Project Structure

```
SGM_Stereo/
├── include/
│   ├── image.hpp           # Image processing library
│   └── sgm.hpp             # SGM algorithm core
├── src/
│   └── main.cpp            # Main program and tests
├── LICENSE                 # MIT License
└── README.md              # This file
```

### Compilation and Execution

**Requirements:**
- GCC 13+ or Clang 16+
- C++23 standard support

**Compile:**
```bash
g++ -std=c++23 -Wall -Wextra -pedantic -O3 \
    -I include \
    src/main.cpp \
    -o sgm_stereo
```

**Run tests:**
```bash
./sgm_stereo --test
```

**Run demo:**
```bash
./sgm_stereo --demo
```

### Implementation Details

1. **Matching Cost**: SAD (Sum of Absolute Differences) in 3x3 window
2. **8-Direction Aggregation**: Path cost aggregation along 8 directions
3. **Uniqueness Constraint**: Ensure best match is significantly better than second best
4. **Left-Right Consistency**: Eliminate errors in occluded regions
5. **Subpixel Refinement**: Parabolic interpolation for 1/16 pixel accuracy
6. **Confidence Map**: Computed from best and second-best matching costs

### Parameters

- `max_disparity`: Maximum disparity search range (default: 64)
- `p1`: Penalty for disparity change of 1 (default: 10)
- `p2`: Penalty for disparity change > 1 (default: 120)
- `uniqueness_ratio`: Uniqueness constraint ratio (default: 10)
- `window_size`: Matching window size (default: 3)
- `use_subpixel_refinement`: Enable subpixel refinement
- `left_right_consistency`: Enable left-right consistency check

### Acknowledgments

- SGM algorithm proposed by Heiko Hirschmüller in 2005
- Paper: "Accurate and Efficient Stereo Processing by Semi-Global Matching and Mutual Information"
- Widely used in autonomous driving (e.g., Mercedes-Benz, BMW) and robotics

---

## License

MIT License - See [LICENSE](LICENSE) file for details.
