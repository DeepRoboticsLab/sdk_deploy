#pragma once

#include "basic_types.h"
#include "s10_math.h"
#include <cstring>

namespace types {

struct Vec3f;
struct Vec4f;
struct VecXf;
struct Mat3f;
struct MatXf;

namespace detail {

#if defined(__GNUC__) || defined(__clang__)
#define S10_TYPES_NOINLINE __attribute__((noinline))
#define S10_TYPES_COLD __attribute__((noinline, cold))
#else
#define S10_TYPES_NOINLINE
#define S10_TYPES_COLD
#endif

// Inline small-buffer float array with dynamic heap fallback for sizes > InlineCap.
// Zero self-referential pointers: heap_==nullptr means inline fixed_[] is active, so
// default construction is trivial (2 stores) and GCC -O3 generates minimal code.
template <int InlineCap>
struct SmallFloatBuf {
    int size_ = 0;
    int cap_ = InlineCap;
    float* heap_ = nullptr;
    float fixed_[InlineCap];

    SmallFloatBuf() noexcept = default;

    S10_TYPES_NOINLINE explicit SmallFloatBuf(int n, float fill = 0.0f) noexcept {
        init_size(n);
        float* p = data();
        if (fill == 0.0f) {
            if (size_ > 0) std::memset(p, 0, static_cast<size_t>(size_) * sizeof(float));
        } else {
            for (int i = 0; i < size_; ++i) p[i] = fill;
        }
    }

    S10_TYPES_NOINLINE SmallFloatBuf(const float* src, int n) noexcept {
        init_size(n);
        if (size_ > 0 && src) std::memcpy(data(), src, static_cast<size_t>(size_) * sizeof(float));
    }

    S10_TYPES_NOINLINE SmallFloatBuf(const SmallFloatBuf& o) noexcept {
        init_size(o.size_);
        if (size_ > 0) std::memcpy(data(), o.data(), static_cast<size_t>(size_) * sizeof(float));
    }

    S10_TYPES_NOINLINE SmallFloatBuf(SmallFloatBuf&& o) noexcept {
        if (__builtin_expect(o.heap_ == nullptr, 1)) {
            size_ = o.size_;
            if (size_ > 0) std::memcpy(fixed_, o.fixed_, static_cast<size_t>(size_) * sizeof(float));
            o.size_ = 0;
        } else {
            size_ = o.size_;
            cap_ = o.cap_;
            heap_ = o.heap_;
            o.heap_ = nullptr;
            o.cap_ = InlineCap;
            o.size_ = 0;
        }
    }

    ~SmallFloatBuf() noexcept {
        if (__builtin_expect(heap_ != nullptr, 0)) free_heap();
    }

    S10_TYPES_NOINLINE SmallFloatBuf& operator=(const SmallFloatBuf& o) noexcept {
        if (this == &o) return *this;
        if (__builtin_expect(o.size_ > cap_, 0)) grow_no_copy(o.size_);
        size_ = o.size_;
        if (size_ > 0) std::memcpy(data(), o.data(), static_cast<size_t>(size_) * sizeof(float));
        return *this;
    }

    S10_TYPES_NOINLINE SmallFloatBuf& operator=(SmallFloatBuf&& o) noexcept {
        if (this == &o) return *this;
        if (__builtin_expect(heap_ != nullptr, 0)) free_heap();
        if (__builtin_expect(o.heap_ == nullptr, 1)) {
            size_ = o.size_;
            if (size_ > 0) std::memcpy(fixed_, o.fixed_, static_cast<size_t>(size_) * sizeof(float));
            o.size_ = 0;
        } else {
            size_ = o.size_;
            cap_ = o.cap_;
            heap_ = o.heap_;
            o.heap_ = nullptr;
            o.cap_ = InlineCap;
            o.size_ = 0;
        }
        return *this;
    }

    float* data() noexcept { return __builtin_expect(heap_ == nullptr, 1) ? fixed_ : heap_; }
    const float* data() const noexcept { return __builtin_expect(heap_ == nullptr, 1) ? fixed_ : heap_; }

    S10_TYPES_NOINLINE void resize(int n) noexcept {
        if (n < 0) n = 0;
        if (__builtin_expect(n > cap_, 0)) grow_copy(n);
        if (n > size_) {
            std::memset(data() + size_, 0, static_cast<size_t>(n - size_) * sizeof(float));
        }
        size_ = n;
    }

    S10_TYPES_NOINLINE void assign_zero(int n) noexcept {
        if (n < 0) n = 0;
        if (__builtin_expect(n > cap_, 0)) grow_no_copy(n);
        size_ = n;
        if (size_ > 0) std::memset(data(), 0, static_cast<size_t>(size_) * sizeof(float));
    }

    void zero() noexcept {
        if (size_ > 0) std::memset(data(), 0, static_cast<size_t>(size_) * sizeof(float));
    }

private:
    S10_TYPES_COLD void alloc_heap(int n) noexcept {
        heap_ = new float[static_cast<size_t>(n)];
        cap_ = n;
    }
    S10_TYPES_COLD void free_heap() noexcept {
        delete[] heap_;
        heap_ = nullptr;
        cap_ = InlineCap;
    }
    S10_TYPES_COLD void grow_no_copy(int n) noexcept {
        delete[] heap_;
        heap_ = new float[static_cast<size_t>(n)];
        cap_ = n;
    }
    S10_TYPES_COLD void grow_copy(int n) noexcept {
        float* np = new float[static_cast<size_t>(n)];
        if (size_ > 0) std::memcpy(np, data(), static_cast<size_t>(size_) * sizeof(float));
        delete[] heap_;
        heap_ = np;
        cap_ = n;
    }
    void init_size(int n) noexcept {
        if (n < 0) n = 0;
        if (__builtin_expect(n > InlineCap, 0)) alloc_heap(n);
        size_ = n;
    }
};

}  // namespace detail

struct Vec3f {
    float d[3] = {0.0f, 0.0f, 0.0f};

    Vec3f() = default;
    Vec3f(float x, float y, float z) : d{x, y, z} {}

    float& operator()(int i) { return d[i]; }
    const float& operator()(int i) const { return d[i]; }
    int size() const { return 3; }
    int rows() const { return 3; }
    float* data() { return d; }
    const float* data() const { return d; }

    void setZero() { d[0] = d[1] = d[2] = 0.0f; }
    static Vec3f Zero() { return Vec3f(0.0f, 0.0f, 0.0f); }
    float norm() const { return s10_math::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]); }
    const Vec3f& transpose() const { return *this; }

    Vec3f operator*(float s) const { return Vec3f(d[0] * s, d[1] * s, d[2] * s); }
    Vec3f operator+(const Vec3f& o) const { return Vec3f(d[0] + o.d[0], d[1] + o.d[1], d[2] + o.d[2]); }
    Vec3f operator-(const Vec3f& o) const { return Vec3f(d[0] - o.d[0], d[1] - o.d[1], d[2] - o.d[2]); }
    Vec3f& operator+=(const Vec3f& o) { d[0] += o.d[0]; d[1] += o.d[1]; d[2] += o.d[2]; return *this; }
    Vec3f& operator-=(const Vec3f& o) { d[0] -= o.d[0]; d[1] -= o.d[1]; d[2] -= o.d[2]; return *this; }

    struct CommaInit {
        float* ptr;
        int idx;
        CommaInit& operator,(float v) {
            if (idx < 3) ptr[idx++] = v;
            return *this;
        }
    };
    CommaInit operator<<(float v) {
        d[0] = v;
        return CommaInit{d, 1};
    }
};

inline Vec3f operator*(float s, const Vec3f& v) { return v * s; }

struct VecXf {
    using Index = int;
    detail::SmallFloatBuf<64> buf;

    VecXf() = default;
    explicit VecXf(int n) : buf(n, 0.0f) {}
    VecXf(const float* p, int n) : buf(p, n) {}

    float& operator()(int i) { return buf.data()[i]; }
    const float& operator()(int i) const { return buf.data()[i]; }
    int size() const { return buf.size_; }
    int rows() const { return buf.size_; }
    float* data() { return buf.data(); }
    const float* data() const { return buf.data(); }
    void resize(int n) { buf.resize(n); }

    void setZero() { buf.zero(); }
    void setZero(int n) { buf.assign_zero(n); }

    static VecXf Zero(int n) { return VecXf(n); }
    static VecXf Ones(int n) {
        VecXf v;
        v.buf = detail::SmallFloatBuf<64>(n, 1.0f);
        return v;
    }

    const VecXf& transpose() const { return *this; }

    VecXf operator*(float s) const {
        VecXf out(buf.size_);
        const float* p = buf.data();
        float* q = out.buf.data();
        for (int i = 0; i < buf.size_; ++i) q[i] = p[i] * s;
        return out;
    }
    VecXf& operator*=(float s) {
        float* p = buf.data();
        for (int i = 0; i < buf.size_; ++i) p[i] *= s;
        return *this;
    }
    VecXf& operator+=(const VecXf& o) {
        float* p = buf.data();
        const float* q = o.buf.data();
        for (int i = 0; i < buf.size_; ++i) p[i] += q[i];
        return *this;
    }
    VecXf& operator-=(const VecXf& o) {
        float* p = buf.data();
        const float* q = o.buf.data();
        for (int i = 0; i < buf.size_; ++i) p[i] -= q[i];
        return *this;
    }
    VecXf operator+(const VecXf& o) const {
        VecXf out(*this);
        out += o;
        return out;
    }
    VecXf operator-(const VecXf& o) const {
        VecXf out(*this);
        out -= o;
        return out;
    }

    float maxCoeff(Index* idx = nullptr) const {
        if (buf.size_ <= 0) {
            if (idx) *idx = 0;
            return 0.0f;
        }
        const float* p = buf.data();
        int best = 0;
        for (int i = 1; i < buf.size_; ++i) {
            if (p[i] > p[best]) best = i;
        }
        if (idx) *idx = best;
        return p[best];
    }

    float minCoeff(Index* idx = nullptr) const {
        if (buf.size_ <= 0) {
            if (idx) *idx = 0;
            return 0.0f;
        }
        const float* p = buf.data();
        int best = 0;
        for (int i = 1; i < buf.size_; ++i) {
            if (p[i] < p[best]) best = i;
        }
        if (idx) *idx = best;
        return p[best];
    }

    struct SegmentProxy {
        float* ptr;
        int len;
        void setZero() {
            if (len > 0) std::memset(ptr, 0, static_cast<size_t>(len) * sizeof(float));
        }
        SegmentProxy& operator=(const SegmentProxy& o) {
            if (len > 0) std::memcpy(ptr, o.ptr, static_cast<size_t>(len) * sizeof(float));
            return *this;
        }
        SegmentProxy& operator=(const VecXf& o) {
            if (len > 0) std::memcpy(ptr, o.data(), static_cast<size_t>(len) * sizeof(float));
            return *this;
        }
        operator VecXf() const { return VecXf(ptr, len); }
    };

    SegmentProxy segment(int start, int len) { return SegmentProxy{buf.data() + start, len}; }
    VecXf segment(int start, int len) const { return VecXf(buf.data() + start, len); }

    struct CommaInit {
        VecXf* vec;
        int idx;
        CommaInit& operator,(float v) {
            if (idx < vec->size()) (*vec)(idx++) = v;
            return *this;
        }
        CommaInit& operator,(const Vec3f& v) {
            for (int i = 0; i < 3 && idx < vec->size(); ++i) (*vec)(idx++) = v(i);
            return *this;
        }
        CommaInit& operator,(const Vec4f& v);
        CommaInit& operator,(const VecXf& v) {
            for (int i = 0; i < v.size() && idx < vec->size(); ++i) (*vec)(idx++) = v(i);
            return *this;
        }
    };

    CommaInit operator<<(float v) {
        if (buf.size_ > 0) buf.data()[0] = v;
        return CommaInit{this, 1};
    }
    CommaInit operator<<(const Vec3f& v) {
        CommaInit ci{this, 0};
        return (ci, v);
    }
    CommaInit operator<<(const Vec4f& v);
    CommaInit operator<<(const VecXf& v) {
        CommaInit ci{this, 0};
        return (ci, v);
    }
};

inline VecXf operator*(float s, const VecXf& v) { return v * s; }

struct Vec4f {
    float d[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    Vec4f() = default;
    Vec4f(float a, float b, float c, float e) : d{a, b, c, e} {}

    float& operator()(int i) { return d[i]; }
    const float& operator()(int i) const { return d[i]; }
    int size() const { return 4; }
    int rows() const { return 4; }
    float* data() { return d; }
    const float* data() const { return d; }

    void setZero() { d[0] = d[1] = d[2] = d[3] = 0.0f; }
    static Vec4f Zero() { return Vec4f(0.0f, 0.0f, 0.0f, 0.0f); }

    VecXf replicate(int times, int /*cols*/ = 1) const {
        VecXf out(4 * times);
        for (int t = 0; t < times; ++t) {
            for (int i = 0; i < 4; ++i) {
                out(t * 4 + i) = d[i];
            }
        }
        return out;
    }

    struct CommaInit {
        float* ptr;
        int idx;
        CommaInit& operator,(float v) {
            if (idx < 4) ptr[idx++] = v;
            return *this;
        }
        CommaInit& operator,(const Vec3f& v) {
            for (int i = 0; i < 3 && idx < 4; ++i) ptr[idx++] = v(i);
            return *this;
        }
    };
    CommaInit operator<<(float v) {
        d[0] = v;
        return CommaInit{d, 1};
    }
    CommaInit operator<<(const Vec3f& v) {
        d[0] = v(0); d[1] = v(1); d[2] = v(2);
        return CommaInit{d, 3};
    }
};

inline VecXf::CommaInit& VecXf::CommaInit::operator,(const Vec4f& v) {
    for (int i = 0; i < 4 && idx < vec->size(); ++i) (*vec)(idx++) = v(i);
    return *this;
}

inline VecXf::CommaInit VecXf::operator<<(const Vec4f& v) {
    CommaInit ci{this, 0};
    return (ci, v);
}

struct Mat3f {
    float d[9] = {0.0f};

    Mat3f() = default;
    float& operator()(int r, int c) { return d[r * 3 + c]; }
    const float& operator()(int r, int c) const { return d[r * 3 + c]; }

    void setZero() { std::memset(d, 0, sizeof(d)); }
    void setIdentity() {
        setZero();
        d[0] = d[4] = d[8] = 1.0f;
    }
    static Mat3f Zero() { return Mat3f(); }
    static Mat3f Identity() {
        Mat3f m;
        m.setIdentity();
        return m;
    }

    Mat3f transpose() const {
        Mat3f m;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                m(r, c) = (*this)(c, r);
            }
        }
        return m;
    }

    Vec3f operator*(const Vec3f& v) const {
        return Vec3f(
            d[0] * v(0) + d[1] * v(1) + d[2] * v(2),
            d[3] * v(0) + d[4] * v(1) + d[5] * v(2),
            d[6] * v(0) + d[7] * v(1) + d[8] * v(2));
    }
};

struct MatXf {
    int r_ = 0;
    int c_ = 0;
    detail::SmallFloatBuf<128> buf;

    MatXf() = default;
    MatXf(int r, int c) : r_(r), c_(c), buf(r * c, 0.0f) {}

    static MatXf Zero(int r, int c) { return MatXf(r, c); }

    int rows() const { return r_; }
    int cols() const { return c_; }
    float& operator()(int r, int c) { return buf.data()[r * c_ + c]; }
    const float& operator()(int r, int c) const { return buf.data()[r * c_ + c]; }

    struct ColProxy {
        MatXf* m;
        int col;
        ColProxy& operator=(const VecXf& v) {
            const int n = (m->r_ < v.size()) ? m->r_ : v.size();
            for (int i = 0; i < n; ++i) {
                (*m)(i, col) = v(i);
            }
            return *this;
        }
    };

    struct RowProxy {
        MatXf* m;
        int row;
        RowProxy& operator=(const Vec3f& v) {
            const int n = (m->c_ < 3) ? m->c_ : 3;
            for (int j = 0; j < n; ++j) {
                (*m)(row, j) = v(j);
            }
            return *this;
        }
    };

    ColProxy col(int c) { return ColProxy{this, c}; }
    RowProxy row(int r) { return RowProxy{this, r}; }
};

using JointCmdMat = MatXf;

const float gravity = 9.815;

struct RobotBasicState {
    Vec3f base_rpy;
    Vec4f base_quat;
    Mat3f base_rot_mat;
    Vec3f base_omega;
    Vec3f base_acc;
    MatXf flt_base_acc_mat;
    VecXf joint_pos;
    VecXf joint_vel;
    VecXf joint_tau;

    RobotBasicState(int dof = 16) {
        base_rpy.setZero();
        base_quat.setZero();
        base_rot_mat.setIdentity();
        base_omega.setZero();
        base_acc.setZero();
        flt_base_acc_mat = MatXf::Zero(20, 3);
        joint_pos = VecXf::Zero(dof);
        joint_vel = VecXf::Zero(dof);
        joint_tau = VecXf::Zero(dof);
    }
};

struct RobotAction {
    VecXf goal_joint_pos;
    VecXf goal_joint_vel;
    VecXf kp;
    VecXf kd;
    VecXf tau_ff;

    MatXf ConvertToMat() {
        MatXf res(goal_joint_pos.rows(), 5);
        res.col(0) = kp;
        res.col(1) = goal_joint_pos;
        res.col(2) = kd;
        res.col(3) = goal_joint_vel;
        res.col(4) = tau_ff;
        return res;
    }
};

}  // namespace types
