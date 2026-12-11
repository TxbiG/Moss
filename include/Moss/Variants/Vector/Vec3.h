// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#pragma once

#include <Moss/Variants/TStaticArray.h>
#include <Moss/Variants/Vector/Float3.h>
#include <Moss/Moss_stdinc.h>
#include <Moss/Variants/Math/MathTypes.h>
#include <Moss/Variants/Vector/UVec4.h>

MOSS_SUPPRESS_WARNINGS_BEGIN

/// 3 component vector (stored as 4 vectors).
/// Note that we keep the 4th component the same as the 3rd component to avoid divisions by zero when MOSS_FLOATING_POINT_EXCEPTIONS_ENABLED defined
class [[nodiscard]] alignas(MOSS_VECTOR_ALIGNMENT) Vec3 {
public:
	MOSS_OVERRIDE_NEW_DELETE

	// Underlying vector type
	// using Type = Moss_f32vec4_t;
#if defined(MOSS_SIMD_SSE)
	using Type = __m128; // Moss_Simd128f
#elif defined(MOSS_SIMD_NEON)
	using Type = float32x4_t; // Moss_Simd128f
#else
	using Type = Vec4::Type;
#endif

	// Argument type
	using ArgType = const Vec3;

	/// Constructor
								Vec3() = default; // Intentionally not initialized for performance reasons
								Vec3(const Vec3 &inRHS) = default;
	Vec3 &						operator = (const Vec3 &inRHS) = default;
	explicit MOSS_INLINE		Vec3(const Vec4 inRHS);
	MOSS_INLINE					Vec3(Type inRHS) : mValue(inRHS)				{ CheckW(); }

	/// Load 3 floats from memory
	explicit MOSS_INLINE		Vec3(const Float3 &inV);

	/// Create a vector from 3 components
	MOSS_INLINE					Vec3(float inX, float inY, float inZ);

	/// Vector with all zeros
	static MOSS_INLINE Vec3		Zero();

	/// Vector with all ones
	static MOSS_INLINE Vec3		One();

	/// Vector with all NaN's
	static MOSS_INLINE Vec3		NaN();

	/// Vectors with the principal axis
	static MOSS_INLINE Vec3		AxisX()										{ return Vec3(1, 0, 0); }
	static MOSS_INLINE Vec3		AxisY()										{ return Vec3(0, 1, 0); }
	static MOSS_INLINE Vec3		AxisZ()										{ return Vec3(0, 0, 1); }

	/// Replicate inV across all components
	static MOSS_INLINE Vec3		Replicate(float inV);

	/// Load 3 floats from memory (reads 32 bits extra which it doesn't use)
	static MOSS_INLINE Vec3		LoadFloat3Unsafe(const Float3 &inV);

	/// Return the minimum value of each of the components
	static MOSS_INLINE Vec3		Min(const Vec3 inV1, const Vec3 inV2);

	/// Return the maximum of each of the components
	static MOSS_INLINE Vec3		Max(const Vec3 inV1, const Vec3 inV2);

	/// Clamp a vector between min and max (component wise)
	static MOSS_INLINE Vec3		Clamp(const Vec3 inV, const Vec3 inMin, const Vec3 inMax);

	/// Equals (component wise)
	static MOSS_INLINE UVec4	Equals(const Vec3 inV1, const Vec3 inV2);

	/// Less than (component wise)
	static MOSS_INLINE UVec4	Less(const Vec3 inV1, const Vec3 inV2);

	/// Less than or equal (component wise)
	static MOSS_INLINE UVec4	LessOrEqual(const Vec3 inV1, const Vec3 inV2);

	/// Greater than (component wise)
	static MOSS_INLINE UVec4	Greater(const Vec3 inV1, const Vec3 inV2);

	/// Greater than or equal (component wise)
	static MOSS_INLINE UVec4	GreaterOrEqual(const Vec3 inV1, const Vec3 inV2);

	/// Calculates inMul1 * inMul2 + inAdd
	static MOSS_INLINE Vec3		FusedMultiplyAdd(const Vec3 inMul1, const Vec3 inMul2, const Vec3 inAdd);

	/// Component wise select, returns inNotSet when highest bit of inControl = 0 and inSet when highest bit of inControl = 1
	static MOSS_INLINE Vec3		Select(const Vec3 inNotSet, const Vec3 inSet, const UVec4 inControl);

	/// Logical or (component wise)
	static MOSS_INLINE Vec3		Or(const Vec3 inV1, const Vec3 inV2);

	/// Logical xor (component wise)
	static MOSS_INLINE Vec3		Xor(const Vec3 inV1, const Vec3 inV2);

	/// Logical and (component wise)
	static MOSS_INLINE Vec3		And(const Vec3 inV1, const Vec3 inV2);

	/// Get unit vector given spherical coordinates
	/// inTheta \f$\in [0, \pi]\f$ is angle between vector and z-axis
	/// inPhi \f$\in [0, 2 \pi]\f$ is the angle in the xy-plane starting from the x axis and rotating counter clockwise around the z-axis
	static MOSS_INLINE Vec3		UnitSpherical(float inTheta, float inPhi);

	/// A set of vectors uniformly spanning the surface of a unit sphere, usable for debug purposes
	MOSS_API static const TStaticArray<Vec3, 1026> sUnitSphere;

	/// Get random unit vector
	template <class Rand>
	static inline Vec3			Random(Rand &inRandom);

	/// Get individual components
#if defined(MOSS_SIMD_SSE)
 	MOSS_INLINE float			GetX() const									{ return _mm_cvtss_f32(mValue); }
	MOSS_INLINE float			GetY() const									{ return mF32[1]; }
	MOSS_INLINE float			GetZ() const									{ return mF32[2]; }
#elif defined(MOSS_SIMD_NEON)
	MOSS_INLINE float			GetX() const									{ return vgetq_lane_f32(mValue, 0); }
	MOSS_INLINE float			GetY() const									{ return vgetq_lane_f32(mValue, 1); }
	MOSS_INLINE float			GetZ() const									{ return vgetq_lane_f32(mValue, 2); }
#else
	MOSS_INLINE float			GetX() const									{ return mF32[0]; }
	MOSS_INLINE float			GetY() const									{ return mF32[1]; }
	MOSS_INLINE float			GetZ() const									{ return mF32[2]; }
#endif

	/// Set individual components
	MOSS_INLINE void			SetX(float inX)									{ mF32[0] = inX; }
	MOSS_INLINE void			SetY(float inY)									{ mF32[1] = inY; }
	MOSS_INLINE void			SetZ(float inZ)									{ mF32[2] = mF32[3] = inZ; } // Assure Z and W are the same

	/// Set all components
	MOSS_INLINE void			Set(float inX, float inY, float inZ)			{ *this = Vec3(inX, inY, inZ); }

	/// Get float component by index
	MOSS_INLINE float			operator [] (uint32_t inCoordinate) const			{ MOSS_ASSERT(inCoordinate < 3); return mF32[inCoordinate]; }

	/// Set float component by index
	MOSS_INLINE void			SetComponent(uint32_t inCoordinate, float inValue)	{ MOSS_ASSERT(inCoordinate < 3); mF32[inCoordinate] = inValue; mValue = FixW(mValue); } // Assure Z and W are the same

	/// Comparison
	MOSS_INLINE bool			operator == (const Vec3 inV2) const;
	MOSS_INLINE bool			operator != (const Vec3 inV2) const				{ return !(*this == inV2); }

	/// Test if two vectors are close
	MOSS_INLINE bool			IsClose(const Vec3 inV2, float inMaxDistSq = MOSS_ZERO_EPSILON) const;

	/// Test if vector is near zero
	MOSS_INLINE bool			IsNearZero(float inMaxDistSq = MOSS_ZERO_EPSILON) const;

	/// Test if vector is normalized
	MOSS_INLINE bool			IsNormalized(float inTolerance = 1.0e-6f) const;

	/// Test if vector contains NaN elements
	MOSS_INLINE bool			IsNaN() const;

	/// Multiply two float vectors (component wise)
	MOSS_INLINE Vec3			operator * (const Vec3 inV2) const;

	/// Multiply vector with float
	MOSS_INLINE Vec3			operator * (float inV2) const;

	/// Multiply vector with float
	inline friend Vec3			operator * (float inV1, const Vec3 inV2);

	/// Divide vector by float
	MOSS_INLINE Vec3			operator / (float inV2) const;

	/// Multiply vector with float
	MOSS_INLINE Vec3 &			operator *= (float inV2);

	/// Multiply vector with vector
	MOSS_INLINE Vec3 &			operator *= (const Vec3 inV2);

	/// Divide vector by float
	MOSS_INLINE Vec3 &			operator /= (float inV2);

	/// Add two float vectors (component wise)
	MOSS_INLINE Vec3			operator + (const Vec3 inV2) const;

	/// Add two float vectors (component wise)
	MOSS_INLINE Vec3 &			operator += (const Vec3 inV2);

	/// Negate
	MOSS_INLINE Vec3			operator - () const;

	/// Subtract two float vectors (component wise)
	MOSS_INLINE Vec3			operator - (const Vec3 inV2) const;

	/// Subtract two float vectors (component wise)
	MOSS_INLINE Vec3 &			operator -= (const Vec3 inV2);

	/// Divide (component wise)
	MOSS_INLINE Vec3			operator / (const Vec3 inV2) const;

	/// Swizzle the elements in inV
	template<uint32_t SwizzleX, uint32_t SwizzleY, uint32_t SwizzleZ>
	MOSS_INLINE Vec3			Swizzle() const;

	/// Replicate the X component to all components
	MOSS_INLINE Vec4			SplatX() const;

	/// Replicate the Y component to all components
	MOSS_INLINE Vec4			SplatY() const;

	/// Replicate the Z component to all components
	MOSS_INLINE Vec4			SplatZ() const;

	/// Get index of component with lowest value
	MOSS_INLINE int				GetLowestComponentIndex() const;

	/// Get index of component with highest value
	MOSS_INLINE int				GetHighestComponentIndex() const;

	/// Return the absolute value of each of the components
	MOSS_INLINE Vec3			Abs() const;

	/// Reciprocal vector (1 / value) for each of the components
	MOSS_INLINE Vec3			Reciprocal() const;

	/// Cross product
	MOSS_INLINE Vec3			Cross(const Vec3 inV2) const;

	/// Dot product, returns the dot product in X, Y and Z components
	MOSS_INLINE Vec3			DotV(const Vec3 inV2) const;

	/// Dot product, returns the dot product in X, Y, Z and W components
	MOSS_INLINE Vec4			DotV4(const Vec3 inV2) const;

	/// Dot product
	MOSS_INLINE float			Dot(const Vec3 inV2) const;

	/// Squared length of vector
	MOSS_INLINE float			LengthSq() const;

	/// Length of vector
	MOSS_INLINE float			Length() const;

	/// Normalize vector
	MOSS_INLINE Vec3			Normalized() const;

	/// Normalize vector or return inZeroValue if the length of the vector is zero
	MOSS_INLINE Vec3			NormalizedOr(const Vec3 inZeroValue) const;

	/// Store 3 floats to memory
	MOSS_INLINE void			StoreFloat3(Float3 *outV) const;

	/// Convert each component from a float to an int
	MOSS_INLINE UVec4			ToInt() const;

	/// Reinterpret Vec3 as a UVec4 (doesn't change the bits)
	MOSS_INLINE UVec4			ReinterpretAsInt() const;

	/// Get the minimum of X, Y and Z
	MOSS_INLINE float			ReduceMin() const;

	/// Get the maximum of X, Y and Z
	MOSS_INLINE float			ReduceMax() const;

	/// Component wise square root
	MOSS_INLINE Vec3			Sqrt() const;

	/// Get normalized vector that is perpendicular to this vector
	MOSS_INLINE Vec3			GetNormalizedPerpendicular() const;

	/// Get vector that contains the sign of each element (returns 1.0f if positive, -1.0f if negative)
	MOSS_INLINE Vec3			GetSign() const;

	/// To String
	friend ostream&				operator << (ostream &inStream, const Vec3 inV)
	{
		inStream << inV.mF32[0] << ", " << inV.mF32[1] << ", " << inV.mF32[2];
		return inStream;
	}

	/// Internal helper function that checks that W is equal to Z, so e.g. dividing by it should not generate div by 0
	MOSS_INLINE void			CheckW() const;

	/// Internal helper function that ensures that the Z component is replicated to the W component to prevent divisions by zero
	static MOSS_INLINE Type		FixW(Type inValue);

	union
	{
		Type					mValue;
		float					mF32[4];
	};
};

// radians
// degrees
// sin
// cos
// tan
// asin
// acos
// atan
// sinh
// cosh
// tanh
// asinh
// acosh
// atanh
// distance

static_assert(std::is_trivial<Vec3>(), "Is supposed to be a trivial type!");

MOSS_SUPPRESS_WARNINGS_END

#include "Vec3.inl"