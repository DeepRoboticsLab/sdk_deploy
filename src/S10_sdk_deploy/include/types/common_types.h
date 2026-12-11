#pragma once

#include "basic_types.h"
#include <cmath>
#include <cstring>
#include <vector>

namespace types {

struct Vec3f;
struct Vec4f;
struct VecXf;
struct Mat3f;
struct MatXf;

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
    float norm() const { return std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]); }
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
    std::vector<float> d;

    VecXf() = default;
    explicit VecXf(int n) : d(static_cast<size_t>(n), 0.0f) {}
    VecXf(const float* p, int n) : d(p, p + n) {}

    float& operator()(int i) { return d[static_cast<size_t>(i)]; }
    const float& operator()(int i) const { return d[static_cast<size_t>(i)]; }
    int size() const { return static_cast<int>(d.size()); }
    int rows() const { return static_cast<int>(d.size()); }
    float* data() { return d.data(); }
    const float* data() const { return d.data(); }
    void resize(int n) { d.resize(static_cast<size_t>(n), 0.0f); }

    void setZero() {
        for (float& v : d) v = 0.0f;
    }
    void setZero(int n) { d.assign(static_cast<size_t>(n), 0.0f); }

    static VecXf Zero(int n) { return VecXf(n); }
    static VecXf Ones(int n) {
        VecXf v;
        v.d.assign(static_cast<size_t>(n), 1.0f);
        return v;
    }

    const VecXf& transpose() const { return *this; }

    VecXf operator*(float s) const {
        VecXf out(size());
        for (size_t i = 0; i < d.size(); ++i) out.d[i] = d[i] * s;
        return out;
    }
    VecXf& operator*=(float s) {
        for (float& v : d) v *= s;
        return *this;
    }
    VecXf& operator+=(const VecXf& o) {
        for (size_t i = 0; i < d.size(); ++i) d[i] += o.d[i];
        return *this;
    }
    VecXf& operator-=(const VecXf& o) {
        for (size_t i = 0; i < d.size(); ++i) d[i] -= o.d[i];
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
        if (d.empty()) {
            if (idx) *idx = 0;
            return 0.0f;
        }
        int best = 0;
        for (int i = 1; i < size(); ++i) {
            if (d[static_cast<size_t>(i)] > d[static_cast<size_t>(best)]) best = i;
        }
        if (idx) *idx = best;
        return d[static_cast<size_t>(best)];
    }

    float minCoeff(Index* idx = nullptr) const {
        if (d.empty()) {
            if (idx) *idx = 0;
            return 0.0f;
        }
        int best = 0;
        for (int i = 1; i < size(); ++i) {
            if (d[static_cast<size_t>(i)] < d[static_cast<size_t>(best)]) best = i;
        }
        if (idx) *idx = best;
        return d[static_cast<size_t>(best)];
    }

    struct SegmentProxy {
        float* ptr;
        int len;
        void setZero() {
            for (int i = 0; i < len; ++i) ptr[i] = 0.0f;
        }
        SegmentProxy& operator=(const SegmentProxy& o) {
            for (int i = 0; i < len; ++i) ptr[i] = o.ptr[i];
            return *this;
        }
        SegmentProxy& operator=(const VecXf& o) {
            for (int i = 0; i < len; ++i) ptr[i] = o(i);
            return *this;
        }
        operator VecXf() const { return VecXf(ptr, len); }
    };

    SegmentProxy segment(int start, int len) { return SegmentProxy{d.data() + start, len}; }
    VecXf segment(int start, int len) const { return VecXf(d.data() + start, len); }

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
        if (!d.empty()) d[0] = v;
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
    std::vector<float> d;

    MatXf() = default;
    MatXf(int r, int c) : r_(r), c_(c), d(static_cast<size_t>(r * c), 0.0f) {}

    static MatXf Zero(int r, int c) { return MatXf(r, c); }

    int rows() const { return r_; }
    int cols() const { return c_; }
    float& operator()(int r, int c) { return d[static_cast<size_t>(r * c_ + c)]; }
    const float& operator()(int r, int c) const { return d[static_cast<size_t>(r * c_ + c)]; }

    struct ColProxy {
        MatXf* m;
        int col;
        ColProxy& operator=(const VecXf& v) {
            for (int i = 0; i < m->r_ && i < v.size(); ++i) {
                (*m)(i, col) = v(i);
            }
            return *this;
        }
    };

    struct RowProxy {
        MatXf* m;
        int row;
        RowProxy& operator=(const Vec3f& v) {
            for (int j = 0; j < m->c_ && j < 3; ++j) {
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
