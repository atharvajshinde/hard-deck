#pragma once
// N-dimensional multilinear lookup tables (Table1D / Table2D / Table3D).
//
// Data layout is row-major with the LAST axis varying fastest:
//   Table2D t({xs, ys}, data)  ->  data[i * ys.size() + j] = f(xs[i], ys[j])
//
// Out-of-range inputs are linearly extrapolated from the edge segment by default.
// This matches the Stevens & Lewis F-16 Fortran table routines, which extrapolate
// at every edge. `Edge::Clamp` holds the edge value instead.
//
// Construction validates and may allocate; operator() never allocates.

#include <array>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace Core {

enum class Edge { Extrapolate, Clamp };

template <std::size_t N>
class TableND {
    static_assert(N >= 1 && N <= 4, "TableND supports 1..4 dimensions");

public:
    using Axes = std::array<std::vector<double>, N>;

    TableND() = default;

    TableND(Axes axes, std::vector<double> data, Edge edge = Edge::Extrapolate)
        : axes_(std::move(axes)), data_(std::move(data)), edge_(edge) {
        std::size_t expected = 1;
        for (std::size_t d = 0; d < N; ++d) {
            const auto& a = axes_[d];
            if (a.size() < 2)
                throw std::invalid_argument("Table axis " + std::to_string(d) + " needs >= 2 breakpoints");
            for (std::size_t i = 1; i < a.size(); ++i)
                if (!(a[i] > a[i - 1]))
                    throw std::invalid_argument("Table axis " + std::to_string(d) +
                                                " breakpoints must be strictly increasing");
            expected *= a.size();
        }
        if (data_.size() != expected)
            throw std::invalid_argument("Table data has " + std::to_string(data_.size()) +
                                        " values, expected " + std::to_string(expected));
        std::size_t stride = 1;
        for (std::size_t d = N; d-- > 0;) {
            strides_[d] = stride;
            stride *= axes_[d].size();
        }
    }

    [[nodiscard]] const Axes& axes() const noexcept { return axes_; }
    [[nodiscard]] const std::vector<double>& data() const noexcept { return data_; }
    [[nodiscard]] bool empty() const noexcept { return data_.empty(); }

    template <typename... Args>
    [[nodiscard]] double operator()(Args... args) const noexcept {
        static_assert(sizeof...(Args) == N, "wrong number of table arguments");
        const std::array<double, N> x{static_cast<double>(args)...};
        return eval(x);
    }

    [[nodiscard]] double eval(const std::array<double, N>& x) const noexcept {
        std::array<std::size_t, N> lo{};
        std::array<double, N> t{};
        for (std::size_t d = 0; d < N; ++d) {
            const auto& a = axes_[d];
            const std::size_t i = segment(a, x[d]);
            double frac = (x[d] - a[i]) / (a[i + 1] - a[i]);
            if (edge_ == Edge::Clamp) frac = frac < 0.0 ? 0.0 : (frac > 1.0 ? 1.0 : frac);
            lo[d] = i;
            t[d] = frac;
        }
        // Sum over the 2^N hypercube corners. Fixed order, so the result is deterministic.
        double sum = 0.0;
        for (std::size_t corner = 0; corner < (std::size_t{1} << N); ++corner) {
            double w = 1.0;
            std::size_t idx = 0;
            for (std::size_t d = 0; d < N; ++d) {
                const bool hi = (corner >> (N - 1 - d)) & 1u;
                w *= hi ? t[d] : (1.0 - t[d]);
                idx += (lo[d] + (hi ? 1 : 0)) * strides_[d];
            }
            sum += w * data_[idx];
        }
        return sum;
    }

private:
    // Index i of the segment [a[i], a[i+1]] used for x; edge segments are used outside the range.
    static std::size_t segment(const std::vector<double>& a, double x) noexcept {
        std::size_t lo = 0, hi = a.size() - 1;  // invariant: answer in [lo, hi-1]
        if (!(x > a[0])) return 0;               // also catches NaN -> 0 (NaN propagates via frac)
        if (x >= a[hi]) return hi - 1;
        while (hi - lo > 1) {
            const std::size_t mid = (lo + hi) / 2;
            if (x >= a[mid]) lo = mid; else hi = mid;
        }
        return lo;
    }

    Axes axes_{};
    std::vector<double> data_{};
    std::array<std::size_t, N> strides_{};
    Edge edge_{Edge::Extrapolate};
};

using Table1D = TableND<1>;
using Table2D = TableND<2>;
using Table3D = TableND<3>;

} // namespace Core
