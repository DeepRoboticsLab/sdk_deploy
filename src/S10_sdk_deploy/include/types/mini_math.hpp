#pragma once

#include <cmath>
#include <cstddef>
#include <cstring>
#include <ostream>
#include <type_traits>
#include <vector>

namespace mini_math {

template <typename T>
struct RowPrint {
    const T* ptr;
    int len;
};

template <typename T>
inline std::ostream& operator<<(std::ostream& os, const RowPrint<T>& r) {
    for (int i = 0; i < r.len; ++i) {
        if (i > 0) os << ' ';
        os << r.ptr[i];
    }
    return os;
}

template <typename T>
class DynVec;

template <typename T, int N>
class SmallVec {
public:
    using Index = std::ptrdiff_t;
    T d[N];

    SmallVec() { setZero(); }

    template <int M = N, typename std::enable_if<M == 3, int>::type = 0>
    SmallVec(T x, T y, T z) { d[0] = x; d[1] = y; d[2] = z; }

    template <int M = N, typename std::enable_if<M == 4, int>::type = 0>
    SmallVec(T x, T y, T z, T w) { d[0] = x; d[1] = y; d[2] = z; d[3] = w; }

    void setZero() { for (int i = 0; i < N; ++i) d[i] = T(0); }
    static SmallVec Zero() { SmallVec v; v.setZero(); return v; }
    static SmallVec Ones() { SmallVec v; for (int i = 0; i < N; ++i) v.d[i] = T(1); return v; }

    template <int M = N, typename std::enable_if<M == 3, int>::type = 0>
    static SmallVec UnitX() { return SmallVec(T(1), T(0), T(0)); }
    template <int M = N, typename std::enable_if<M == 3, int>::type = 0>
    static SmallVec UnitY() { return SmallVec(T(0), T(1), T(0)); }
    template <int M = N, typename std::enable_if<M == 3, int>::type = 0>
    static SmallVec UnitZ() { return SmallVec(T(0), T(0), T(1)); }

    int size() const { return N; }
    int rows() const { return N; }
    int cols() const { return 1; }
    T* data() { return d; }
    const T* data() const { return d; }

    T& operator()(int i) { return d[i]; }
    const T& operator()(int i) const { return d[i]; }
    T& operator[](int i) { return d[i]; }
    const T& operator[](int i) const { return d[i]; }

    T norm() const {
        T s = T(0);
        for (int i = 0; i < N; ++i) s += d[i] * d[i];
        return std::sqrt(s);
    }

    RowPrint<T> transpose() const { return RowPrint<T>{d, N}; }

    SmallVec operator-() const {
        SmallVec r;
        for (int i = 0; i < N; ++i) r.d[i] = -d[i];
        return r;
    }
    SmallVec operator+(const SmallVec& o) const {
        SmallVec r;
        for (int i = 0; i < N; ++i) r.d[i] = d[i] + o.d[i];
        return r;
    }
    SmallVec operator-(const SmallVec& o) const {
        SmallVec r;
        for (int i = 0; i < N; ++i) r.d[i] = d[i] - o.d[i];
        return r;
    }
    SmallVec& operator+=(const SmallVec& o) {
        for (int i = 0; i < N; ++i) d[i] += o.d[i];
        return *this;
    }
    SmallVec& operator-=(const SmallVec& o) {
        for (int i = 0; i < N; ++i) d[i] -= o.d[i];
        return *this;
    }

    template <typename S, typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
    SmallVec operator*(S s) const {
        SmallVec r;
        for (int i = 0; i < N; ++i) r.d[i] = static_cast<T>(d[i] * s);
        return r;
    }

    template <typename S, typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
    SmallVec& operator*=(S s) {
        for (int i = 0; i < N; ++i) d[i] = static_cast<T>(d[i] * s);
        return *this;
    }

    DynVec<T> replicate(int row_factor, int col_factor) const;

    struct CommaInit {
        T* ptr;
        int cap;
        int idx;
        template <typename S, typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
        CommaInit& operator,(S val) {
            if (idx < cap) ptr[idx++] = static_cast<T>(val);
            return *this;
        }
        template <int K>
        CommaInit& operator,(const SmallVec<T, K>& v) {
            for (int i = 0; i < K && idx < cap; ++i) ptr[idx++] = v.d[i];
            return *this;
        }
    };

    template <typename S, typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
    CommaInit operator<<(S val) {
        CommaInit c{d, N, 0};
        c.ptr[c.idx++] = static_cast<T>(val);
        return c;
    }
    template <int K>
    CommaInit operator<<(const SmallVec<T, K>& v) {
        CommaInit c{d, N, 0};
        for (int i = 0; i < K && c.idx < c.cap; ++i) c.ptr[c.idx++] = v.d[i];
        return c;
    }
};

template <typename S, typename T, int N,
          typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
inline SmallVec<T, N> operator*(S s, const SmallVec<T, N>& v) {
    return v * s;
}

template <typename T>
class DynVec {
public:
    using Index = std::ptrdiff_t;
    std::vector<T> v;

    DynVec() = default;
    explicit DynVec(int n) : v(static_cast<size_t>(n), T(0)) {}
    DynVec(const T* ptr, int n) : v(ptr, ptr + n) {}

    void setZero() { for (auto& x : v) x = T(0); }
    void setZero(int n) { v.assign(static_cast<size_t>(n), T(0)); }
    void resize(int n) { v.resize(static_cast<size_t>(n), T(0)); }

    static DynVec Zero(int n) { return DynVec(n); }
    static DynVec Ones(int n) {
        DynVec r;
        r.v.assign(static_cast<size_t>(n), T(1));
        return r;
    }

    int size() const { return static_cast<int>(v.size()); }
    int rows() const { return static_cast<int>(v.size()); }
    int cols() const { return 1; }
    T* data() { return v.data(); }
    const T* data() const { return v.data(); }

    T& operator()(int i) { return v[static_cast<size_t>(i)]; }
    const T& operator()(int i) const { return v[static_cast<size_t>(i)]; }
    T& operator[](int i) { return v[static_cast<size_t>(i)]; }
    const T& operator[](int i) const { return v[static_cast<size_t>(i)]; }

    RowPrint<T> transpose() const { return RowPrint<T>{v.data(), size()}; }

    T maxCoeff(Index* out_idx = nullptr) const {
        if (v.empty()) { if (out_idx) *out_idx = 0; return T(0); }
        Index best = 0;
        T bv = v[0];
        for (size_t i = 1; i < v.size(); ++i) {
            if (v[i] > bv) { bv = v[i]; best = static_cast<Index>(i); }
        }
        if (out_idx) *out_idx = best;
        return bv;
    }

    T minCoeff(Index* out_idx = nullptr) const {
        if (v.empty()) { if (out_idx) *out_idx = 0; return T(0); }
        Index best = 0;
        T bv = v[0];
        for (size_t i = 1; i < v.size(); ++i) {
            if (v[i] < bv) { bv = v[i]; best = static_cast<Index>(i); }
        }
        if (out_idx) *out_idx = best;
        return bv;
    }

    DynVec operator+(const DynVec& o) const {
        DynVec r(size());
        for (size_t i = 0; i < v.size(); ++i) r.v[i] = v[i] + o.v[i];
        return r;
    }
    DynVec operator-(const DynVec& o) const {
        DynVec r(size());
        for (size_t i = 0; i < v.size(); ++i) r.v[i] = v[i] - o.v[i];
        return r;
    }
    DynVec& operator+=(const DynVec& o) {
        for (size_t i = 0; i < v.size(); ++i) v[i] += o.v[i];
        return *this;
    }
    DynVec& operator-=(const DynVec& o) {
        for (size_t i = 0; i < v.size(); ++i) v[i] -= o.v[i];
        return *this;
    }

    template <typename S, typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
    DynVec operator*(S s) const {
        DynVec r(size());
        for (size_t i = 0; i < v.size(); ++i) r.v[i] = static_cast<T>(v[i] * s);
        return r;
    }

    template <typename S, typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
    DynVec& operator*=(S s) {
        for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<T>(v[i] * s);
        return *this;
    }

    struct SegmentProxy {
        T* ptr;
        int len;
        void setZero() { for (int i = 0; i < len; ++i) ptr[i] = T(0); }
        SegmentProxy& operator=(const SegmentProxy& o) {
            for (int i = 0; i < len; ++i) ptr[i] = o.ptr[i];
            return *this;
        }
        SegmentProxy& operator=(const DynVec& o) {
            for (int i = 0; i < len; ++i) ptr[i] = o.v[static_cast<size_t>(i)];
            return *this;
        }
        operator DynVec() const { return DynVec(ptr, len); }
        T& operator()(int i) { return ptr[i]; }
        const T& operator()(int i) const { return ptr[i]; }
        int size() const { return len; }
    };

    SegmentProxy segment(int start, int len) { return SegmentProxy{v.data() + start, len}; }
    DynVec segment(int start, int len) const { return DynVec(v.data() + start, len); }

    struct CommaInit {
        T* ptr;
        int cap;
        int idx;
        template <typename S, typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
        CommaInit& operator,(S val) {
            if (idx < cap) ptr[idx++] = static_cast<T>(val);
            return *this;
        }
        template <int K>
        CommaInit& operator,(const SmallVec<T, K>& sv) {
            for (int i = 0; i < K && idx < cap; ++i) ptr[idx++] = sv.d[i];
            return *this;
        }
        CommaInit& operator,(const DynVec<T>& dv) {
            for (int i = 0; i < dv.size() && idx < cap; ++i) ptr[idx++] = dv.v[static_cast<size_t>(i)];
            return *this;
        }
    };

    template <typename S, typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
    CommaInit operator<<(S val) {
        CommaInit c{v.data(), size(), 0};
        if (c.idx < c.cap) c.ptr[c.idx++] = static_cast<T>(val);
        return c;
    }
    template <int K>
    CommaInit operator<<(const SmallVec<T, K>& sv) {
        CommaInit c{v.data(), size(), 0};
        for (int i = 0; i < K && c.idx < c.cap; ++i) c.ptr[c.idx++] = sv.d[i];
        return c;
    }
    CommaInit operator<<(const DynVec<T>& dv) {
        CommaInit c{v.data(), size(), 0};
        for (int i = 0; i < dv.size() && c.idx < c.cap; ++i) c.ptr[c.idx++] = dv.v[static_cast<size_t>(i)];
        return c;
    }
};

template <typename S, typename T,
          typename std::enable_if<std::is_arithmetic<S>::value, int>::type = 0>
inline DynVec<T> operator*(S s, const DynVec<T>& v) {
    return v * s;
}

template <typename T, int N>
inline DynVec<T> SmallVec<T, N>::replicate(int row_factor, int /*col_factor*/) const {
    DynVec<T> r(N * row_factor);
    for (int k = 0; k < row_factor; ++k) {
        for (int i = 0; i < N; ++i) r.v[static_cast<size_t>(k * N + i)] = d[i];
    }
    return r;
}

template <typename T>
class Mat3 {
public:
    T m[9];  // row-major

    Mat3() { setZero(); }
    void setZero() { for (int i = 0; i < 9; ++i) m[i] = T(0); }
    void setIdentity() {
        setZero();
        m[0] = m[4] = m[8] = T(1);
    }

    T& operator()(int r, int c) { return m[r * 3 + c]; }
    const T& operator()(int r, int c) const { return m[r * 3 + c]; }

    Mat3 inverse() const {
        const T a = m[0], b = m[1], c = m[2];
        const T d = m[3], e = m[4], f = m[5];
        const T g = m[6], h = m[7], i = m[8];
        const T c00 = e * i - f * h;
        const T c01 = -(d * i - f * g);
        const T c02 = d * h - e * g;
        const T c10 = -(b * i - c * h);
        const T c11 = a * i - c * g;
        const T c12 = -(a * h - b * g);
        const T c20 = b * f - c * e;
        const T c21 = -(a * f - c * d);
        const T c22 = a * e - b * d;
        const T det = a * c00 + b * c01 + c * c02;
        const T inv_det = (det != T(0)) ? (T(1) / det) : T(0);
        Mat3 r;
        r.m[0] = c00 * inv_det; r.m[1] = c10 * inv_det; r.m[2] = c20 * inv_det;
        r.m[3] = c01 * inv_det; r.m[4] = c11 * inv_det; r.m[5] = c21 * inv_det;
        r.m[6] = c02 * inv_det; r.m[7] = c12 * inv_det; r.m[8] = c22 * inv_det;
        return r;
    }

    SmallVec<T, 3> operator*(const SmallVec<T, 3>& x) const {
        return SmallVec<T, 3>(
            m[0] * x.d[0] + m[1] * x.d[1] + m[2] * x.d[2],
            m[3] * x.d[0] + m[4] * x.d[1] + m[5] * x.d[2],
            m[6] * x.d[0] + m[7] * x.d[1] + m[8] * x.d[2]);
    }
};

template <typename T>
class DynMat {
public:
    int r_{0}, c_{0};
    std::vector<T> d_;  // row-major

    DynMat() = default;
    DynMat(int r, int c) : r_(r), c_(c), d_(static_cast<size_t>(r * c), T(0)) {}

    static DynMat Zero(int r, int c) { return DynMat(r, c); }
    int rows() const { return r_; }
    int cols() const { return c_; }

    T& operator()(int r, int c) { return d_[static_cast<size_t>(r * c_ + c)]; }
    const T& operator()(int r, int c) const { return d_[static_cast<size_t>(r * c_ + c)]; }

    struct ColProxy {
        DynMat* mat;
        int col;
        ColProxy& operator=(const DynVec<T>& v) {
            int n = (mat->r_ < v.size()) ? mat->r_ : v.size();
            for (int r = 0; r < n; ++r) (*mat)(r, col) = v(r);
            return *this;
        }
    };

    struct RowProxy {
        DynMat* mat;
        int row;
        RowProxy& operator=(const RowPrint<T>& rp) {
            int n = (mat->c_ < rp.len) ? mat->c_ : rp.len;
            for (int c = 0; c < n; ++c) (*mat)(row, c) = rp.ptr[c];
            return *this;
        }
        RowProxy& operator=(const DynVec<T>& v) {
            int n = (mat->c_ < v.size()) ? mat->c_ : v.size();
            for (int c = 0; c < n; ++c) (*mat)(row, c) = v(c);
            return *this;
        }
    };

    ColProxy col(int c) { return ColProxy{this, c}; }
    RowProxy row(int r) { return RowProxy{this, r}; }
};

}  // namespace mini_math
