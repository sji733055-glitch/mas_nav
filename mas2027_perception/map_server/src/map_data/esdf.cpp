#include "map_data/esdf.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace map_data {
namespace {
constexpr double kInf = 1.0e20;

constexpr int kMaxEdtThreads = 2;
constexpr int kMinCellsPerEdtThread = 16384;

inline int edtThreadCount(int width, int height) {
    const long cells = static_cast<long>(width) * static_cast<long>(height);
    const int by_size = static_cast<int>(cells / kMinCellsPerEdtThread);
    return std::clamp(by_size, 1, kMaxEdtThreads);
}

inline void computeEDT1DNoAlloc(const std::vector<double>& f, std::vector<double>& d,
    std::vector<int>& v, std::vector<double>& z) {
    const int n = static_cast<int>(f.size());
    std::fill(d.begin(), d.end(), kInf);
    if (n <= 0) {
        return;
    }

    int k = 0;
    v[0] = 0;
    z[0] = -kInf;
    z[1] = kInf;

    for (int q = 1; q < n; ++q) {
        double s = 0.0;
        while (true) {
            const int p = v[static_cast<size_t>(k)];
            const double fq = f[static_cast<size_t>(q)];
            const double fp = f[static_cast<size_t>(p)];
            if (fq >= kInf && fp >= kInf) {
                s = kInf;
            } else {
                s = ((fq + static_cast<double>(q * q)) - (fp + static_cast<double>(p * p))) /
                    (2.0 * static_cast<double>(q - p));
            }
            if (k <= 0 || s > z[static_cast<size_t>(k)]) {
                break;
            }
            --k; // pop back
        }
        ++k;
        v[static_cast<size_t>(k)] = q;
        z[static_cast<size_t>(k)] = s;
        z[static_cast<size_t>(k) + 1] = kInf;
    }

    int kk = 0;
    for (int q = 0; q < n; ++q) {
        while (z[static_cast<size_t>(kk) + 1] < static_cast<double>(q)) {
            ++kk;
        }
        const int p = v[static_cast<size_t>(kk)];
        d[static_cast<size_t>(q)] =
            static_cast<double>((q - p) * (q - p)) + f[static_cast<size_t>(p)];
    }
}
} // namespace

void ESDF::computeEDT2D(
    int width, int height, const std::vector<uint8_t>& mask, std::vector<double>& dist_sq_out) {
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("ESDF::computeEDT2D: invalid width/height");
    }
    const size_t expected = static_cast<size_t>(width) * static_cast<size_t>(height);
    if (mask.size() != expected) {
        throw std::invalid_argument("ESDF::computeEDT2D: mask size mismatch");
    }

    std::vector<double> tmp(expected, kInf);
    [[maybe_unused]] const int threads = edtThreadCount(width, height);

#ifdef _OPENMP
#pragma omp parallel num_threads(threads) if (threads > 1)
#endif
    // 对width方向进行一维距离变换
    {
        std::vector<double> f_row(static_cast<size_t>(width));
        std::vector<double> d_row(static_cast<size_t>(width));
        std::vector<int> v_row(static_cast<size_t>(width));
        std::vector<double> z_row(static_cast<size_t>(width) + 1);

#ifdef _OPENMP
#pragma omp for
#endif
        for (int y = 0; y < height; ++y) {
            // 遍历mask 赋值为0.0 或 kInf（无穷）
            const size_t row = static_cast<size_t>(y) * static_cast<size_t>(width);
            for (int x = 0; x < width; ++x) {
                f_row[static_cast<size_t>(x)] =
                    (mask[row + static_cast<size_t>(x)] == 0U) ? 0.0 : kInf;
            }
            //只对一维数组x方向进行距离变换
            computeEDT1DNoAlloc(f_row, d_row, v_row, z_row);
            for (int x = 0; x < width; ++x) {
                tmp[row + static_cast<size_t>(x)] = d_row[static_cast<size_t>(x)];
            }
        }
    }

    dist_sq_out.assign(expected, kInf);

#ifdef _OPENMP
#pragma omp parallel num_threads(threads) if (threads > 1)
#endif
    //对height方向进行一维距离变换
    {
        std::vector<double> f_col(static_cast<size_t>(height));
        std::vector<double> d_col(static_cast<size_t>(height));
        std::vector<int> v_col(static_cast<size_t>(height));
        std::vector<double> z_col(static_cast<size_t>(height) + 1);

#ifdef _OPENMP
#pragma omp for
#endif
        for (int x = 0; x < width; ++x) {
            // 遍历tmp 将上面对x的距离场计算结果赋值给f_col
            for (int y = 0; y < height; ++y) {
                f_col[static_cast<size_t>(y)] =
                    tmp[static_cast<size_t>(y) * static_cast<size_t>(width) +
                        static_cast<size_t>(x)];
            }
            // 对一维数组y方向进行距离变换
            computeEDT1DNoAlloc(f_col, d_col, v_col, z_col);
            for (int y = 0; y < height; ++y) {
                dist_sq_out[static_cast<size_t>(y) * static_cast<size_t>(width) +
                            static_cast<size_t>(x)] = d_col[static_cast<size_t>(y)];
            }
        }
    }
}

void ESDF::build_esdf(const map_data::GridGeometry2D& geometry, const std::vector<uint8_t>& mask) {
    // Build from the final 2D obstacle mask.
    // mask=0 作为障碍源，保存以米为单位的原始有符号距离。
    if (!geometry.isValid()) {
        throw std::invalid_argument("ESDF::build_esdf: invalid grid metadata");
    }

    const int width = geometry.width();
    const int height = geometry.height();
    const double resolution = geometry.resolution();
    const size_t expected = geometry.cellCount();
    if (mask.size() != expected) {
        throw std::invalid_argument("ESDF::build_esdf: mask size mismatch");
    }

    std::vector<double> dist_sq_pos;
    computeEDT2D(width, height, mask, dist_sq_pos);

    std::vector<uint8_t> inv_mask(expected, 0U);
    for (size_t i = 0; i < expected; ++i) {
        inv_mask[i] = (mask[i] == 0U) ? 1U : 0U;
    }

    std::vector<double> dist_sq_neg;
    computeEDT2D(width, height, inv_mask, dist_sq_neg);

    std::vector<double> dist_m(expected);
    for (size_t i = 0; i < expected; ++i) {
        double raw = 0.0;
        if (mask[i] == 1U) {
            raw =
                (dist_sq_pos[i] >= 1.0e19) ? kFarDistance : std::sqrt(dist_sq_pos[i]) * resolution;
        } else {
            raw = (dist_sq_neg[i] >= 1.0e19) ? -kFarDistance
                                             : -std::sqrt(dist_sq_neg[i]) * resolution;
        }
        dist_m[i] = std::isfinite(raw) ? raw : ((mask[i] == 1U) ? kFarDistance : -kFarDistance);
    }

    std::lock_guard<std::mutex> lock(mutex_);
    geometry_ = geometry;
    dist_m_.swap(dist_m);
}

map_data::GridGeometry2D ESDF::geometry() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return geometry_;
}

std::vector<double> ESDF::distances() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dist_m_;
}

} // namespace map_data
