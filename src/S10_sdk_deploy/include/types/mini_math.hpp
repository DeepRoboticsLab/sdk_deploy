#pragma once

#include <cmath>
#include <initializer_list>

namespace mini_math {

template <typename T, int MaxN>
class Vector;

namespace detail {

template <typename T>
inline void fill(T* first, T* last, const T& value) {
    while (first != last) *first++ = value;
}

template <typename T>
inline void copy(const T* first, const T* last, T* dest) {
    while (first != last) *dest++ = *first++;
}

constexpr int min_size(int a, int b) { return b < a ? b : a; }

// Vector << Vector initializes elements, rather than writing to a stream.
template <typename Stream>
struct output_stream { using type = Stream; };
template <typename T, int N>
struct output_stream<Vector<T, N>> {};

}  // namespace detail

template <typename T, int MaxR, int MaxC>
class Matrix;

template <typename T, int MaxN>
class Vector {
public:
    using Index = int;
    static constexpr int Capacity = MaxN;

    Vector() : n_(MaxN) { detail::fill(data_, data_ + MaxN, T(0)); }
    explicit Vector(int n) : n_(n) { detail::fill(data_, data_ + MaxN, T(0)); }
    explicit Vector(T x) : n_(1) { data_[0] = x; }
    Vector(std::initializer_list<T> values) : n_(static_cast<int>(values.size())) {
        detail::fill(data_, data_ + MaxN, T(0));
        detail::copy(values.begin(), values.end(), data_);
    }
    Vector(T x, T y) : n_(2) { data_[0] = x; data_[1] = y; }
    Vector(T x, T y, T z) : n_(3) { data_[0] = x; data_[1] = y; data_[2] = z; }
    Vector(T x, T y, T z, T w) : n_(4) {
        data_[0] = x; data_[1] = y; data_[2] = z; data_[3] = w;
    }
    template <int M>
    Vector(const Vector<T, M>& other) : n_(detail::min_size(other.size(), MaxN)) {
        detail::fill(data_, data_ + MaxN, T(0));
        for (int i = 0; i < n_; ++i) data_[i] = other(i);
    }
    template <int M>
    Vector& operator=(const Vector<T, M>& other) {
        n_ = detail::min_size(other.size(), MaxN);
        detail::fill(data_, data_ + MaxN, T(0));
        for (int i = 0; i < n_; ++i) data_[i] = other(i);
        return *this;
    }

    static Vector Zero(int n = MaxN) { return Vector(n); }
    static Vector Ones(int n = MaxN) {
        Vector result(n);
        detail::fill(result.data_, result.data_ + n, T(1));
        return result;
    }

    int size() const { return n_; }
    int rows() const { return n_; }
    int cols() const { return 1; }
    T* data() { return data_; }
    const T* data() const { return data_; }

    T& operator()(int i) { return data_[i]; }
    T operator()(int i) const { return data_[i]; }
    T& operator[](int i) { return data_[i]; }
    T operator[](int i) const { return data_[i]; }

    Vector& setZero() { detail::fill(data_, data_ + n_, T(0)); return *this; }
    Vector& setZero(int n) {
        n_ = detail::min_size(n, MaxN);
        detail::fill(data_, data_ + n_, T(0));
        return *this;
    }
    Vector& setOnes() { detail::fill(data_, data_ + n_, T(1)); return *this; }
    Vector& setOnes(int n) {
        n_ = detail::min_size(n, MaxN);
        detail::fill(data_, data_ + n_, T(1));
        return *this;
    }

    struct SegmentProxy {
        T* data;
        int count;

        SegmentProxy& setZero() {
            detail::fill(data, data + count, T(0));
            return *this;
        }
        int size() const { return count; }
        T& operator()(int i) { return data[i]; }
        T operator()(int i) const { return data[i]; }
        T& operator[](int i) { return data[i]; }
        T operator[](int i) const { return data[i]; }

        operator Vector() const {
            Vector result(count);
            detail::copy(data, data + count, result.data_);
            return result;
        }
    };

    SegmentProxy segment(int start, int count) { return SegmentProxy{data_ + start, count}; }

    Vector segment(int start, int count) const {
        Vector result(count);
        detail::copy(data_ + start, data_ + start + count, result.data_);
        return result;
    }

    Vector<T, (MaxN > 64 ? MaxN : 64)> replicate(int row_factor, int col_factor) const {
        constexpr int OutMax = (MaxN > 64 ? MaxN : 64);
        const int total = detail::min_size(n_ * row_factor * col_factor, OutMax);
        Vector<T, OutMax> result(total);
        int out = 0;
        for (int r = 0; r < row_factor && out < total; ++r) {
            for (int c = 0; c < col_factor && out < total; ++c) {
                for (int i = 0; i < n_ && out < total; ++i) {
                    result(out++) = data_[i];
                }
            }
        }
        return result;
    }

    template <int M>
    T dot(const Vector<T, M>& other) const {
        T sum = T(0);
        for (int i = 0; i < detail::min_size(n_, other.size()); ++i) sum += data_[i] * other(i);
        return sum;
    }

    template <int M>
    Vector cross(const Vector<T, M>& other) const {
        Vector result(3);
        result(0) = data_[1] * other(2) - data_[2] * other(1);
        result(1) = data_[2] * other(0) - data_[0] * other(2);
        result(2) = data_[0] * other(1) - data_[1] * other(0);
        return result;
    }

    Matrix<T, 1, MaxN> transpose() const {
        Matrix<T, 1, MaxN> result(1, n_);
        for (int i = 0; i < n_; ++i) result(0, i) = data_[i];
        return result;
    }

    T norm() const {
        T sum = T(0);
        for (int i = 0; i < n_; ++i) sum += data_[i] * data_[i];
        return std::sqrt(sum);
    }
    T squaredNorm() const {
        T sum = T(0);
        for (int i = 0; i < n_; ++i) sum += data_[i] * data_[i];
        return sum;
    }

    T maxCoeff(int* index = nullptr) const {
        int best = 0;
        for (int i = 1; i < n_; ++i) if (data_[i] > data_[best]) best = i;
        if (index) *index = best;
        return data_[best];
    }
    T minCoeff(int* index = nullptr) const {
        int best = 0;
        for (int i = 1; i < n_; ++i) if (data_[i] < data_[best]) best = i;
        if (index) *index = best;
        return data_[best];
    }

    Vector& operator+=(const Vector& other) {
        for (int i = 0; i < n_; ++i) data_[i] += other.data_[i];
        return *this;
    }
    Vector& operator-=(const Vector& other) {
        for (int i = 0; i < n_; ++i) data_[i] -= other.data_[i];
        return *this;
    }
    Vector& operator*=(T value) {
        for (int i = 0; i < n_; ++i) data_[i] *= value;
        return *this;
    }
    Vector& operator/=(T value) {
        for (int i = 0; i < n_; ++i) data_[i] /= value;
        return *this;
    }

    template <typename U, int M>
    struct CommaInitializer {
        Vector& value;
        int index = 0;

        template <typename V>
        CommaInitializer& operator<<(const V& item) {
            append(item);
            return *this;
        }

        template <typename V>
        CommaInitializer& operator,(const V& item) {
            append(item);
            return *this;
        }

        template <typename U2, int M2>
        void append(const Vector<U2, M2>& other) {
            for (int i = 0; i < other.size(); ++i) push(other(i));
        }

        void append(T item) { push(item); }

        void push(T item) {
            if (index < MaxN) value.data_[index++] = item;
        }
    };

    CommaInitializer<T, MaxN> operator<<(T item) {
        return CommaInitializer<T, MaxN>{*this, 0} << item;
    }

    template <typename U>
    CommaInitializer<T, MaxN> operator<<(const U& item) {
        return CommaInitializer<T, MaxN>{*this, 0} << item;
    }

    Vector operator-() const {
        Vector result(n_);
        for (int i = 0; i < n_; ++i) result.data_[i] = -data_[i];
        return result;
    }

    template <typename OStream, typename = typename detail::output_stream<OStream>::type>
    friend OStream& operator<<(OStream& stream, const Vector& vector) {
        for (int i = 0; i < vector.size(); ++i) {
            if (i) stream << ' ';
            stream << vector(i);
        }
        return stream;
    }

private:
    int n_;
    T data_[MaxN];
};

template <typename T, int MaxR, int MaxC>
class Matrix {
public:
    Matrix() : rows_(MaxR), cols_(MaxC) {
        detail::fill(data_, data_ + MaxR * MaxC, T(0));
    }
    Matrix(int rows, int cols) : rows_(detail::min_size(rows, MaxR)), cols_(detail::min_size(cols, MaxC)) {
        detail::fill(data_, data_ + MaxR * MaxC, T(0));
    }

    static Matrix Zero(int rows = MaxR, int cols = MaxC) { return Matrix(rows, cols); }
    static Matrix Identity(int rows = MaxR, int cols = MaxC) {
        Matrix result(rows, cols);
        for (int i = 0; i < detail::min_size(rows, cols); ++i) result(i, i) = T(1);
        return result;
    }

    int rows() const { return rows_; }
    int cols() const { return cols_; }
    int size() const { return rows_ * cols_; }
    T* data() { return data_; }
    const T* data() const { return data_; }

    T& operator()(int row, int col) { return data_[row * cols_ + col]; }
    const T& operator()(int row, int col) const { return data_[row * cols_ + col]; }

    T dot(const Matrix& other) const {
        T sum = T(0);
        for (int r = 0; r < detail::min_size(rows_, other.rows_); ++r)
            for (int c = 0; c < detail::min_size(cols_, other.cols_); ++c)
                sum += (*this)(r, c) * other(r, c);
        return sum;
    }

    Matrix& setZero() {
        detail::fill(data_, data_ + rows_ * cols_, T(0));
        return *this;
    }
    Matrix& setIdentity() {
        setZero();
        for (int i = 0; i < detail::min_size(rows_, cols_); ++i) (*this)(i, i) = T(1);
        return *this;
    }

    Matrix transpose() const {
        Matrix result(cols_, rows_);
        for (int r = 0; r < rows_; ++r)
            for (int c = 0; c < cols_; ++c)
                result(c, r) = (*this)(r, c);
        return result;
    }

    Matrix inverse() const {
        Matrix result(rows_, cols_);
        if (rows_ != 3 || cols_ != 3) return result;
        const T a = (*this)(0, 0), b = (*this)(0, 1), c = (*this)(0, 2);
        const T d = (*this)(1, 0), e = (*this)(1, 1), f = (*this)(1, 2);
        const T g = (*this)(2, 0), h = (*this)(2, 1), i = (*this)(2, 2);
        const T c0 = e * i - f * h;
        const T c1 = h * c - i * b;
        const T c2 = b * f - c * e;
        const T det = c0 * (*this)(0, 0) + c1 * (*this)(1, 0) + c2 * (*this)(2, 0);
        const T invdet = T(1) / det;
        result(0, 0) = c0 * invdet;
        result(0, 1) = c1 * invdet;
        result(0, 2) = c2 * invdet;
        result(1, 0) = (f * g - d * i) * invdet;
        result(1, 1) = (i * a - g * c) * invdet;
        result(1, 2) = (c * d - a * f) * invdet;
        result(2, 0) = (d * h - e * g) * invdet;
        result(2, 1) = (g * b - h * a) * invdet;
        result(2, 2) = (a * e - b * d) * invdet;
        return result;
    }

    struct ColProxy {
        Matrix* matrix;
        int col;
        template <int N>
        ColProxy& operator=(const Vector<T, N>& values) {
            for (int r = 0; r < matrix->rows_; ++r) (*matrix)(r, col) = values(r);
            return *this;
        }
    };

    struct RowProxy {
        Matrix* matrix;
        int row;
        template <int N>
        RowProxy& operator=(const Vector<T, N>& values) {
            for (int c = 0; c < matrix->cols_; ++c) (*matrix)(row, c) = values(c);
            return *this;
        }
        template <int R2, int C2>
        RowProxy& operator=(const Matrix<T, R2, C2>& values) {
            for (int c = 0; c < matrix->cols_; ++c) (*matrix)(row, c) = values(0, c);
            return *this;
        }
    };

    ColProxy col(int col) { return ColProxy{this, col}; }
    ColProxy col(int col) const { return ColProxy{const_cast<Matrix*>(this), col}; }
    RowProxy row(int row) { return RowProxy{this, row}; }
    RowProxy row(int row) const { return RowProxy{const_cast<Matrix*>(this), row}; }

    template <typename OStream>
    friend OStream& operator<<(OStream& stream, const Matrix& matrix) {
        for (int r = 0; r < matrix.rows(); ++r) {
            for (int c = 0; c < matrix.cols(); ++c) {
                if (c) stream << ' ';
                stream << matrix(r, c);
            }
            if (r + 1 < matrix.rows()) stream << '\n';
        }
        return stream;
    }

private:
    int rows_;
    int cols_;
    T data_[MaxR * MaxC];
};

template <typename T, int N>
Vector<T, N> operator+(const Vector<T, N>& a, const Vector<T, N>& b) {
    Vector<T, N> result(a.size());
    for (int i = 0; i < a.size(); ++i) result(i) = a(i) + b(i);
    return result;
}

template <typename T, int N>
Vector<T, N> operator-(const Vector<T, N>& a, const Vector<T, N>& b) {
    Vector<T, N> result(a.size());
    for (int i = 0; i < a.size(); ++i) result(i) = a(i) - b(i);
    return result;
}

template <typename T, int N>
Vector<T, N> operator*(const Vector<T, N>& a, T value) {
    Vector<T, N> result(a.size());
    for (int i = 0; i < a.size(); ++i) result(i) = a(i) * value;
    return result;
}

template <typename T, int N>
Vector<T, N> operator*(T value, const Vector<T, N>& a) { return a * value; }

template <typename T, int N>
Vector<T, N> operator/(const Vector<T, N>& a, T value) {
    Vector<T, N> result(a.size());
    for (int i = 0; i < a.size(); ++i) result(i) = a(i) / value;
    return result;
}

template <typename T, int N>
T dot(const Vector<T, N>& a, const Vector<T, N>& b) { return a.dot(b); }

template <typename T, int N>
Vector<T, N> cross(const Vector<T, N>& a, const Vector<T, N>& b) { return a.cross(b); }

template <typename T, int R, int C, int VCap>
Vector<T, R> operator*(const Matrix<T, R, C>& matrix, const Vector<T, VCap>& vector) {
    Vector<T, R> result(matrix.rows());
    for (int r = 0; r < matrix.rows(); ++r) {
        T sum = matrix.cols() > 0 ? matrix(r, 0) * vector(0) : T(0);
        for (int c = 1; c < matrix.cols(); ++c) sum += matrix(r, c) * vector(c);
        result(r) = sum;
    }
    return result;
}

template <typename T, int R, int C>
Matrix<T, R, C> operator*(const Matrix<T, R, C>& a, const Matrix<T, C, C>& b) {
    Matrix<T, R, C> result(a.rows(), b.cols());
    for (int r = 0; r < a.rows(); ++r)
        for (int c = 0; c < b.cols(); ++c) {
            T sum = T(0);
            for (int k = 0; k < a.cols(); ++k) sum += a(r, k) * b(k, c);
            result(r, c) = sum;
        }
    return result;
}

}  // namespace mini_math
