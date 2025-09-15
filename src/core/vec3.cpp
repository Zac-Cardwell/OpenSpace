#include "core/vec3.h"

// ─────────────────────────────────────────────────────────────
// Constructors
// ─────────────────────────────────────────────────────────────

Vec3::Vec3() : x(0), y(0), z(0) {}

Vec3::Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}


// ─────────────────────────────────────────────────────────────
// Arithmetic Operators
// ─────────────────────────────────────────────────────────────

Vec3 Vec3::operator+(const Vec3& other) const {
    return Vec3(x + other.x, y + other.y, z + other.z);
}

Vec3 Vec3::operator+(double scalar) const {
    return Vec3(x + scalar, y + scalar, z + scalar);
}

Vec3 Vec3::operator-(const Vec3& other) const {
    return Vec3(x - other.x, y - other.y, z - other.z);
}

Vec3 Vec3::operator*(double scalar) const {
    return Vec3(x * scalar, y * scalar, z * scalar);
}

Vec3 Vec3::operator*(const Vec3& other) const {
    return Vec3(x * other.x, y * other.y, z * other.z);
}

Vec3 Vec3::operator/(double scalar) const {
    return Vec3(x / scalar, y / scalar, z / scalar);
}


// ─────────────────────────────────────────────────────────────
// Compound Assignment Operators
// ─────────────────────────────────────────────────────────────

Vec3& Vec3::operator+=(const Vec3& other) {
    x += other.x; y += other.y; z += other.z;
    return *this;
}

Vec3& Vec3::operator-=(const Vec3& other) {
    x -= other.x; y -= other.y; z -= other.z;
    return *this;
}

Vec3& Vec3::operator*=(double scalar) {
    x *= scalar; y *= scalar; z *= scalar;
    return *this;
}

Vec3& Vec3::operator/=(double scalar) {
    x /= scalar; y /= scalar; z /= scalar;
    return *this;
}


// ─────────────────────────────────────────────────────────────
// Vector Operations
// ─────────────────────────────────────────────────────────────

/**
 * @brief Returns the Euclidean norm (magnitude) of the vector.
 */
double Vec3::norm() const {
    return std::sqrt(x * x + y * y + z * z);
}

/**
 * @brief Returns a normalized (unit length) version of the vector.
 *        Returns zero vector if norm is zero.
 */
Vec3 Vec3::normalized() const {
    double n = norm();
    return (n > 0) ? *this / n : Vec3();
}

/**
 * @brief Returns the squared norm (avoids sqrt for performance).
 */
double Vec3::normSquared() const {
    return x * x + y * y + z * z;
}


// ─────────────────────────────────────────────────────────────
// Utility Functions
// ─────────────────────────────────────────────────────────────

/**
 * @brief Prints the vector to stdout (for debugging).
 */
void Vec3::print() const {
    printf("Vec3(%.6f, %.6f, %.6f)\n", x, y, z);
}

/**
 * @brief Sets all components to zero.
 */
void Vec3::zero() {
    x = y = z = 0;
}


// ─────────────────────────────────────────────────────────────
// Non-Member Functions
// ─────────────────────────────────────────────────────────────

/**
 * @brief Computes the dot product of two vectors.
 */
double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/**
 * @brief Computes the cross product of two vectors.
 */
Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}
