#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <ostream>
#include <vector>

namespace lite_math {

template <typename T>
class VecX;

template <typename T, int N>
class FixedVec {
public:
    using Index = int;
    std::array<T, N> d_{};

    FixedVec() { d_.fill(T(0)); }

    template <int M = N, typename std::enable_if<M == 3, int>::type = 0>
    FixedVec(T x, T y, T z) : d_{x, y, z} {}

    template <int M = N, typename std::enable_if<M == 4, int>::type = 0>
    FixedVec(T x, T y, T z, T w) : d_{x, y, z, w} {}

    int rows() const { return N; }
    int cols() const { return 1; }
    int size() const { return N; }
    T* data() { return d_.data(); }
    const T* data() const { return d_.data(); }

    T& operator()(int i) { return d_[static_cast<size_t>(i)]; }
    const T& operator()(int i) const { return d_[static_cast<size_t>(i)]; }
    T& operator[](int i) { return d_[static_cast<size_t>(i)]; }
    const T& operator[](int i) const { return d_[static_cast<size_t>(i)]; }

    void setZero() { d_.fill(T(0)); }

    static FixedVec Zero() { return FixedVec(); }
    static FixedVec Ones() {
        FixedVec v;
        v.d_.fill(T(1));
        return v;
    }

    T norm() const {
        T s = T(0);
        for (int i = 0; i < N; ++i) s += d_[static_cast<size_t>(i)] * d_[static_cast<size_t>(i)];
        return std::sqrt(s);
    }

    FixedVec operator*(T s) const {
        FixedVec r;
        for (int i = 0; i < N; ++i) r.d_[static_cast<size_t>(i)] = d_[static_cast<size_t>(i)] * s;
        return r;
    }
    friend FixedVec operator*(T s, const FixedVec& v) { return v * s; }

    FixedVec operator+(const FixedVec& o) const {
        FixedVec r;
        for (int i = 0; i < N; ++i) r.d_[static_cast<size_t>(i)] = d_[static_cast<size_t>(i)] + o.d_[static_cast<size_t>(i)];
        return r;
    }
    FixedVec operator-(const FixedVec& o) const {
        FixedVec r;
        for (int i = 0; i < N; ++i) r.d_[static_cast<size_t>(i)] = d_[static_cast<size_t>(i)] - o.d_[static_cast<size_t>(i)];
        return r;
    }

    struct TransposeView {
        const FixedVec& v;
        const T& operator()(int i) const { return v(i); }
        int size() const { return N; }
        friend std::ostream& operator<<(std::ostream& os, const TransposeView& tv) {
            for (int i = 0; i < N; ++i) {
                if (i) os << " ";
                os << tv.v(i);
            }
            return os;
        }
    };
    TransposeView transpose() const { return TransposeView{*this}; }

    struct CommaInit {
        FixedVec& v;
        int idx;
        CommaInit& operator,(T val) {
            if (idx < N) v(idx++) = val;
            return *this;
        }
        template <int K>
        CommaInit& operator,(const FixedVec<T, K>& o) {
            for (int i = 0; i < K && idx < N; ++i) v(idx++) = o(i);
            return *this;
        }
    };
    CommaInit operator<<(T val) {
        d_[0] = val;
        return CommaInit{*this, 1};
    }
    template <int K>
    CommaInit operator<<(const FixedVec<T, K>& o) {
        int idx = 0;
        for (int i = 0; i < K && idx < N; ++i) d_[static_cast<size_t>(idx++)] = o(i);
        return CommaInit{*this, idx};
    }

    VecX<T> replicate(int row_factor, int col_factor = 1) const;
};

template <typename T>
class VecX {
public:
    using Index = int;
    std::vector<T> d_;

    VecX() = default;
    explicit VecX(int n) : d_(static_cast<size_t>(n), T(0)) {}
    VecX(const T* ptr, int n) : d_(ptr, ptr + n) {}

    int rows() const { return static_cast<int>(d_.size()); }
    int cols() const { return 1; }
    int size() const { return static_cast<int>(d_.size()); }
    T* data() { return d_.data(); }
    const T* data() const { return d_.data(); }

    T& operator()(int i) { return d_[static_cast<size_t>(i)]; }
    const T& operator()(int i) const { return d_[static_cast<size_t>(i)]; }
    T& operator[](int i) { return d_[static_cast<size_t>(i)]; }
    const T& operator[](int i) const { return d_[static_cast<size_t>(i)]; }

    void resize(int n) { d_.resize(static_cast<size_t>(n)); }
    void setZero() { std::fill(d_.begin(), d_.end(), T(0)); }
    void setZero(int n) { d_.assign(static_cast<size_t>(n), T(0)); }

    static VecX Zero(int n) { return VecX(n); }
    static VecX Ones(int n) {
        VecX v;
        v.d_.assign(static_cast<size_t>(n), T(1));
        return v;
    }

    T maxCoeff(Index* idx = nullptr) const {
        if (d_.empty()) {
            if (idx) *idx = 0;
            return T(0);
        }
        int best = 0;
        for (int i = 1; i < size(); ++i) {
            if (d_[static_cast<size_t>(i)] > d_[static_cast<size_t>(best)]) best = i;
        }
        if (idx) *idx = best;
        return d_[static_cast<size_t>(best)];
    }

    T minCoeff(Index* idx = nullptr) const {
        if (d_.empty()) {
            if (idx) *idx = 0;
            return T(0);
        }
        int best = 0;
        for (int i = 1; i < size(); ++i) {
            if (d_[static_cast<size_t>(i)] < d_[static_cast<size_t>(best)]) best = i;
        }
        if (idx) *idx = best;
        return d_[static_cast<size_t>(best)];
    }

    VecX operator*(T s) const {
        VecX r(size());
        for (int i = 0; i < size(); ++i) r.d_[static_cast<size_t>(i)] = d_[static_cast<size_t>(i)] * s;
        return r;
    }
    friend VecX operator*(T s, const VecX& v) { return v * s; }

    VecX& operator*=(T s) {
        for (auto& x : d_) x *= s;
        return *this;
    }
    VecX& operator+=(const VecX& o) {
        const int n = std::min(size(), o.size());
        for (int i = 0; i < n; ++i) d_[static_cast<size_t>(i)] += o.d_[static_cast<size_t>(i)];
        return *this;
    }
    VecX& operator-=(const VecX& o) {
        const int n = std::min(size(), o.size());
        for (int i = 0; i < n; ++i) d_[static_cast<size_t>(i)] -= o.d_[static_cast<size_t>(i)];
        return *this;
    }

    struct SegmentRef {
        VecX& v;
        int start;
        int len;
        void setZero() {
            for (int i = 0; i < len; ++i) v(start + i) = T(0);
        }
        SegmentRef& operator=(const SegmentRef& rhs) {
            for (int i = 0; i < len; ++i) v(start + i) = rhs.v(rhs.start + i);
            return *this;
        }
        SegmentRef& operator=(const VecX& rhs) {
            for (int i = 0; i < len; ++i) v(start + i) = rhs(i);
            return *this;
        }
        operator VecX() const {
            VecX out(len);
            for (int i = 0; i < len; ++i) out(i) = v(start + i);
            return out;
        }
    };
    SegmentRef segment(int start, int len) { return SegmentRef{*this, start, len}; }
    VecX segment(int start, int len) const {
        VecX out(len);
        for (int i = 0; i < len; ++i) out(i) = d_[static_cast<size_t>(start + i)];
        return out;
    }

    struct TransposeView {
        const VecX& v;
        friend std::ostream& operator<<(std::ostream& os, const TransposeView& tv) {
            for (int i = 0; i < tv.v.size(); ++i) {
                if (i) os << " ";
                os << tv.v(i);
            }
            return os;
        }
    };
    TransposeView transpose() const { return TransposeView{*this}; }

    struct CommaInit {
        VecX& v;
        int idx;
        CommaInit& operator,(T val) {
            if (idx < v.size()) v(idx++) = val;
            return *this;
        }
        template <int K>
        CommaInit& operator,(const FixedVec<T, K>& o) {
            for (int i = 0; i < K && idx < v.size(); ++i) v(idx++) = o(i);
            return *this;
        }
        CommaInit& operator,(const VecX& o) {
            for (int i = 0; i < o.size() && idx < v.size(); ++i) v(idx++) = o(i);
            return *this;
        }
    };
    CommaInit operator<<(T val) {
        if (!d_.empty()) d_[0] = val;
        return CommaInit{*this, 1};
    }
    template <int K>
    CommaInit operator<<(const FixedVec<T, K>& o) {
        int idx = 0;
        for (int i = 0; i < K && idx < size(); ++i) d_[static_cast<size_t>(idx++)] = o(i);
        return CommaInit{*this, idx};
    }
    CommaInit operator<<(const VecX& o) {
        int idx = 0;
        for (int i = 0; i < o.size() && idx < size(); ++i) d_[static_cast<size_t>(idx++)] = o(i);
        return CommaInit{*this, idx};
    }
};

template <typename T, int N>
inline VecX<T> FixedVec<T, N>::replicate(int row_factor, int /*col_factor*/) const {
    VecX<T> out(N * row_factor);
    for (int r = 0; r < row_factor; ++r) {
        for (int i = 0; i < N; ++i) {
            out(r * N + i) = d_[static_cast<size_t>(i)];
        }
    }
    return out;
}

template <typename T>
class Mat3 {
public:
    std::array<T, 9> d_{};

    Mat3() { d_.fill(T(0)); }
    T& operator()(int r, int c) { return d_[static_cast<size_t>(r * 3 + c)]; }
    const T& operator()(int r, int c) const { return d_[static_cast<size_t>(r * 3 + c)]; }

    void setZero() { d_.fill(T(0)); }
    void setIdentity() {
        d_.fill(T(0));
        d_[0] = d_[4] = d_[8] = T(1);
    }

    Mat3 transpose() const {
        Mat3 m;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) m(r, c) = (*this)(c, r);
        return m;
    }

    FixedVec<T, 3> operator*(const FixedVec<T, 3>& v) const {
        FixedVec<T, 3> out;
        for (int r = 0; r < 3; ++r) {
            out(r) = (*this)(r, 0) * v(0) + (*this)(r, 1) * v(1) + (*this)(r, 2) * v(2);
        }
        return out;
    }
};

template <typename T>
class MatX {
public:
    int rows_ = 0;
    int cols_ = 0;
    std::vector<T> d_;

    MatX() = default;
    MatX(int r, int c) : rows_(r), cols_(c), d_(static_cast<size_t>(r * c), T(0)) {}

    static MatX Zero(int r, int c) { return MatX(r, c); }

    int rows() const { return rows_; }
    int cols() const { return cols_; }
    T& operator()(int r, int c) { return d_[static_cast<size_t>(r * cols_ + c)]; }
    const T& operator()(int r, int c) const { return d_[static_cast<size_t>(r * cols_ + c)]; }

    struct ColRef {
        MatX& m;
        int c;
        ColRef& operator=(const VecX<T>& v) {
            const int n = std::min(m.rows_, v.size());
            for (int r = 0; r < n; ++r) m(r, c) = v(r);
            return *this;
        }
    };
    ColRef col(int c) { return ColRef{*this, c}; }

    struct RowRef {
        MatX& m;
        int r;
        RowRef& operator=(const typename FixedVec<T, 3>::TransposeView& tv) {
            const int n = std::min(m.cols_, tv.size());
            for (int c = 0; c < n; ++c) m(r, c) = tv(c);
            return *this;
        }
        RowRef& operator=(const typename FixedVec<T, 4>::TransposeView& tv) {
            const int n = std::min(m.cols_, tv.size());
            for (int c = 0; c < n; ++c) m(r, c) = tv(c);
            return *this;
        }
        RowRef& operator=(const VecX<T>& v) {
            const int n = std::min(m.cols_, v.size());
            for (int c = 0; c < n; ++c) m(r, c) = v(c);
            return *this;
        }
    };
    RowRef row(int r) { return RowRef{*this, r}; }
};

}  // namespace lite_math
