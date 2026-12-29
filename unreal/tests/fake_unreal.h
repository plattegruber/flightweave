// Stand-ins for the two Unreal types the boundary touches, with Unreal's member names, its
// constructor argument orders and its formulas spelled out as the engine source has them
// (Math/Vector.h, Math/Quat.h, VectorQuaternionMultiply2). They use nothing of flightweave's
// maths, so a test that compares the two sides compares two independent implementations.
//
// They were written from the engine's published source, not compiled against it. If Unreal
// ever changes one of these formulas, these tests will not notice; unreal/README.md lists the
// three checks to run once inside the engine.
#pragma once

namespace fake {

template <class T>
struct TVector {
    T X = 0, Y = 0, Z = 0;

    TVector() = default;
    TVector(double x, double y, double z)
        : X(static_cast<T>(x)), Y(static_cast<T>(y)), Z(static_cast<T>(z)) {}

    TVector operator+(const TVector& v) const { return TVector(X + v.X, Y + v.Y, Z + v.Z); }
    TVector operator-(const TVector& v) const { return TVector(X - v.X, Y - v.Y, Z - v.Z); }
    TVector operator*(T s) const { return TVector(X * s, Y * s, Z * s); }
    // FVector::operator^ and FVector::CrossProduct.
    TVector operator^(const TVector& v) const {
        return TVector(Y * v.Z - Z * v.Y, Z * v.X - X * v.Z, X * v.Y - Y * v.X);
    }
    // FVector::operator| and FVector::DotProduct.
    T operator|(const TVector& v) const { return X * v.X + Y * v.Y + Z * v.Z; }
};
using FVector = TVector<double>;   // large world coordinates: double since UE 5.0
using FVector3f = TVector<float>;  // what Chaos keeps for velocities

// Unreal's argument order: X, Y, Z, W.
template <class T>
struct TQuat {
    T X = 0, Y = 0, Z = 0, W = 1;

    TQuat() = default;
    TQuat(double x, double y, double z, double w)
        : X(static_cast<T>(x)), Y(static_cast<T>(y)), Z(static_cast<T>(z)), W(static_cast<T>(w)) {}

    // FQuat::operator*: "this * Q" applies Q first, then this.
    TQuat operator*(const TQuat& q) const {
        return TQuat(W * q.X + X * q.W + Y * q.Z - Z * q.Y,
                     W * q.Y - X * q.Z + Y * q.W + Z * q.X,
                     W * q.Z + X * q.Y - Y * q.X + Z * q.W,
                     W * q.W - X * q.X - Y * q.Y - Z * q.Z);
    }
    // FQuat::RotateVector: v + 2w(q x v) + q x 2(q x v).
    TVector<T> RotateVector(const TVector<T>& v) const {
        const TVector<T> q(X, Y, Z);
        const TVector<T> tt = (q ^ v) * T(2);
        return v + tt * W + (q ^ tt);
    }
};
using FQuat = TQuat<double>;
using FQuat4f = TQuat<float>;  // what Chaos keeps for rotations

}  // namespace fake
