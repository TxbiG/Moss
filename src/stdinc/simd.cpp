#include <Moss/Moss_stdinc.h>

#include <future>


MOSS_SUPPRESS_WARNINGS_BEGIN

// ============================================================================
// Memory Load & Store Operations (Explicit Memory Boundaries)
// ============================================================================
MOSS_INLINE Moss_Simd128i Moss_Simd_i_Load(const void* ptr) {
#if defined(MOSS_SIMD_SSE)
    return _mm_load_si128(reinterpret_cast<const __m128i*>(ptr));
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vld(ptr, 0)
#else
    Moss_Simd128i r{};
    memcpy(&r, ptr, sizeof(r));
    return r;
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_i_LoadU(const void* ptr) {
#if defined(MOSS_SIMD_SSE)
    return _mm_loadu_si128(reinterpret_cast<const __m128i*>(ptr));
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vld(ptr, 0);
#else
    Moss_Simd128i r{};
    memcpy(&r, ptr, sizeof(r));
    return r;
#endif
}
MOSS_INLINE void Moss_Simd_i_Store(void* ptr, Moss_Simd128i v) {
#if defined(MOSS_SIMD_SSE)
    _mm_store_si128(reinterpret_cast<__m128i*>(ptr), v);
#elif defined(MOSS_SIMD_LSX)
    __lsx_vst(v, ptr, 0);
#else
    memcpy(ptr, &v, sizeof(v));
#endif
}
MOSS_INLINE void Moss_Simd_i_StoreU(void* ptr, Moss_Simd128i v) {
#if defined(MOSS_SIMD_SSE)
    _mm_storeu_si128(reinterpret_cast<__m128i*>(ptr), v);
#elif defined(MOSS_SIMD_LSX)
    __lsx_vst(v, ptr, 0);
#else
    memcpy(ptr, &v, sizeof(v));
#endif
}

MOSS_INLINE Moss_Simd128f Moss_Simd_f_Load(const float* ptr) {
#if defined(MOSS_SIMD_SSE)
    return _mm_load_ps(ptr);
#elif defined(MOSS_SIMD_LSX)
    return reinterpret_cast<__m128>(__lsx_vld(ptr, 0));
#else
    Moss_Simd128f r{};
    memcpy(&r, ptr, sizeof(r));
    return r;
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_LoadU(const float* ptr) {
#if defined(MOSS_SIMD_SSE)
    return _mm_loadu_ps(ptr);
#elif defined(MOSS_SIMD_LSX)
    return reinterpret_cast<__m128>(__lsx_vld(ptr, 0));
#else
    Moss_Simd128f r{};
    memcpy(&r, ptr, sizeof(r));
    return r;
#endif
}
MOSS_INLINE void Moss_Simd_f_Store(float* ptr, Moss_Simd128f v) {
#if defined(MOSS_SIMD_SSE)
    _mm_store_ps(ptr, v);
#elif defined(MOSS_SIMD_LSX)
    __lsx_vst(reinterpret_cast<__m128i>(v), ptr, 0);
#else
    memcpy(ptr, &v, sizeof(v));
#endif
}
MOSS_INLINE void Moss_Simd_f_StoreU(float* ptr, Moss_Simd128f v) {
#if defined(MOSS_SIMD_SSE)
    _mm_storeu_ps(ptr, v);
#elif defined(MOSS_SIMD_LSX)
    __lsx_vst(reinterpret_cast<__m128i>(v), ptr, 0);
#else
    memcpy(ptr, &v, sizeof(v));
#endif
}

MOSS_INLINE Moss_Simd128d Moss_Simd_d_Load(const double* ptr) {
#if defined(MOSS_SIMD_SSE)
    return _mm_load_pd(ptr);
#elif defined(MOSS_SIMD_LSX)
    return reinterpret_cast<__m128d>(__lsx_vld(ptr, 0));
#else
    Moss_Simd128d r{};
    memcpy(&r, ptr, sizeof(r));
    return r;
#endif
}
MOSS_INLINE Moss_Simd128d Moss_Simd_d_LoadU(const double* ptr) {
#if defined(MOSS_SIMD_SSE)
    return _mm_loadu_pd(ptr);
#elif defined(MOSS_SIMD_LSX)
    return reinterpret_cast<__m128d>(__lsx_vld(ptr, 0));
#else
    Moss_Simd128d r{};
    memcpy(&r, ptr, sizeof(r));
    return r;
#endif
}
MOSS_INLINE void Moss_Simd_d_Store(double* ptr, Moss_Simd128d v) {
#if defined(MOSS_SIMD_SSE)
    _mm_store_pd(ptr, v);
#elif defined(MOSS_SIMD_LSX)
    __lsx_vst(reinterpret_cast<__m128i>(v), ptr, 0);
#else
    memcpy(ptr, &v, sizeof(v));
#endif
}
MOSS_INLINE void Moss_Simd_d_StoreU(double* ptr, Moss_Simd128d v) {
#if defined(MOSS_SIMD_SSE)
    _mm_storeu_pd(ptr, v);
#elif defined(MOSS_SIMD_LSX)
    __lsx_vst(reinterpret_cast<__m128i>(v), ptr, 0);
#else
    memcpy(ptr, &v, sizeof(v));
#endif
}



// ============================================================================
// Boolean & Bitwise Masks (_b / 128-bit raw register bits)
// ============================================================================
MOSS_INLINE Moss_Simd128i Moss_Simd_b_And(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_and_si128(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vand_v(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vandq_s32(a, b);
#else
    Moss_Simd128i r{};
    for (int i = 0; i < 4; ++i) r.v[i] = a.v[i] & b.v[i];
    return r;
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_b_Or(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_or_si128(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vor_v(a, b);
#elif defined(MOSS_SIMD_NEON)
     return vorrq_s32(a, b);
#else
    Moss_Simd128i r{};
    for (int i = 0; i < 4; ++i) r.v[i] = a.v[i] | b.v[i];
    return r;
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_b_Xor(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_xor_si128(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vxor_v(a, b);
#elif defined(MOSS_SIMD_NEON)
    return veorq_s32(a, b);
#else
    Moss_Simd128i r{};
    for (int i = 0; i < 4; ++i) r.v[i] = a.v[i] ^ b.v[i];
    return r;
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_b_Not(Moss_Simd128i src) {
#if defined(MOSS_SIMD_SSE)
    return _mm_xor_si128(src, _mm_set1_epi32(-1));
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vnor_v(src, src);
#elif defined(MOSS_SIMD_NEON)
    return vmvnq_s32(src);
#else
    Moss_Simd128i r{};
    for (int i = 0; i < 4; ++i) r.v[i] = ~src.v[i];
    return r;

#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_b_AndNot(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_andnot_si128(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vandn_v(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vbicq_s32(b, a); // vbic computes (~a) & b with operands reversed
#else
    Moss_Simd128i r{};
    for (int i = 0; i < 4; ++i) r.v[i] = (~a.v[i]) & b.v[i];
    return r;
#endif
}

// ============================================================================
// 8-Bit Integers / Characters (_c / 16 elements per 128-bit register)
// ============================================================================
MOSS_INLINE Moss_Simd128i Moss_Simd_c_Add(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_add_epi8(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vadd_b(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_c_Sub(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_sub_epi8(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vsub_b(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_c_AddSatU(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_adds_epu8(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vsadd_bu(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_c_SubSatU(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_subs_epu8(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vssub_bu(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_c_MinU(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_min_epu8(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vmin_bu(a, b);
#else
    uint8_t lhs[16], rhs[16], values[16];
    Moss_Simd128i result{};
    static_assert(sizeof(result) == sizeof(lhs), "128-bit integer register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    for (int i = 0; i < 16; ++i) values[i] = lhs[i] < rhs[i] ? lhs[i] : rhs[i];
    memcpy(&result, values, sizeof(result));
    return result;
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_c_MaxU(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_max_epu8(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vmax_bu(a, b);
#else
    return {};
#endif
}

// ============================================================================
// 16-Bit Integers / Shorts (_s / 8 elements per 128-bit register)
// ============================================================================
MOSS_INLINE Moss_Simd128i Moss_Simd_s_Add(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_add_epi16(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vadd_h(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_s_Sub(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_sub_epi16(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vsub_h(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_s_MulLow(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_mullo_epi16(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vmul_h(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_s_ShiftLeft(Moss_Simd128i src, int count) {
#if defined(MOSS_SIMD_SSE)
    return _mm_slli_epi16(src, count);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vsll_h(src, __lsx_vreplgr2vr_h(count));
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_s_ShiftRightA(Moss_Simd128i src, int count) {
#if defined(MOSS_SIMD_SSE)
    return _mm_srai_epi16(src, count);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vsra_h(src, __lsx_vreplgr2vr_h(count));
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_s_ShiftRightL(Moss_Simd128i src, int count) {
#if defined(MOSS_SIMD_SSE)
    return _mm_srli_epi16(src, count);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vsrl_h(src, __lsx_vreplgr2vr_h(count));
#else
    return {};
#endif
}


// ============================================================================
// 32-Bit Integers (_i / 4 elements per 128-bit register)
// ============================================================================
MOSS_INLINE Moss_Simd128i Moss_Simd_i_Set1(int32_t v) {
#if defined(MOSS_SIMD_SSE)
    return _mm_set1_epi32(v);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vreplgr2vr_w(v);
#else
    return {};
#endif
}

MOSS_INLINE Moss_Simd128i Moss_Simd_i_Add(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_add_epi32(a, b); 
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vadd_w(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_i_Sub(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_add_epi32(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vsub_w(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vsubq_s32(a, b);
#else
    return {};
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_i_Mul(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE4_1)
    return _mm_mullo_epi32(a, b);
#elif defined(MOSS_SIMD_SSE)
    // SSE2 fallback for 32-bit integer multiplication
    __m128i tmp1 = _mm_mul_epu32(a, b);
    __m128i tmp2 = _mm_mul_epu32(_mm_srli_si128(a, 4), _mm_srli_si128(b, 4));
    return _mm_unpacklo_epi32(_mm_shuffle_epi32(tmp1, _MM_SHUFFLE(0, 0, 2, 0)), _mm_shuffle_epi32(tmp2, _MM_SHUFFLE(0, 0, 2, 0)));
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vmul_w(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vmulq_s32(a, b);
#else
    return { { a.v[0] * b.v[0], a.v[1] * b.v[1], a.v[2] * b.v[2], a.v[3] * b.v[3] } };
#endif
}
MOSS_INLINE Moss_Simd128i Moss_Simd_i_Cmpeq(Moss_Simd128i a, Moss_Simd128i b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_cmpeq_epi32(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vseq_w(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vreinterpretq_s32_u32(vceqq_s32(a, b));
#else
    return { { a.v[0] == b.v[0] ? -1 : 0, a.v[1] == b.v[1] ? -1 : 0, a.v[2] == b.v[2] ? -1 : 0, a.v[3] == b.v[3] ? -1 : 0 } };
#endif
}
// ============================================================================
// 32-Bit Floating Point (_f / 4 elements per 128-bit register)
// ============================================================================
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Set1(float v) {
#if defined(MOSS_SIMD_SSE)
    return _mm_set1_ps(v);
#elif defined(MOSS_SIMD_LSX)
    union { float f; int32_t i; } u = { v };
    return reinterpret_cast<__m128>(__lsx_vreplgr2vr_w(u.i));
#elif defined(MOSS_SIMD_NEON)
    return vdupq_n_f32(v);
#else
    return { { v, v, v, v } };
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Add(Moss_Simd128f a, Moss_Simd128f b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_add_ps(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfadd_s(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vaddq_f32(a, b);
#else
    return { { a.v[0] + b.v[0], a.v[1] + b.v[1], a.v[2] + b.v[2], a.v[3] + b.v[3] } };
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Sub(Moss_Simd128f a, Moss_Simd128f b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_sub_ps(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfsub_s(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vsubq_f32(a, b);
#else
    return { { a.v[0] - b.v[0], a.v[1] - b.v[1], a.v[2] - b.v[2], a.v[3] - b.v[3] } };
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Mul(Moss_Simd128f a, Moss_Simd128f b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_mul_ps(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfmul_s(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vmulq_f32(a, b);
#else
    return { { a.v[0] * b.v[0], a.v[1] * b.v[1], a.v[2] * b.v[2], a.v[3] * b.v[3] } };
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Div(Moss_Simd128f a, Moss_Simd128f b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_div_ps(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfdiv_s(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vdivq_f32(a, b);
#else
    return { { a.v[0] / b.v[0], a.v[1] / b.v[1], a.v[2] / b.v[2], a.v[3] / b.v[3] } };
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Sqrt(Moss_Simd128f src) {
#if defined(MOSS_SIMD_SSE)
     return _mm_sqrt_ps(src);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfsqrt_s(src);
#elif defined(MOSS_SIMD_NEON)
    return vsqrtq_f32(src);
#else
    return { { std::sqrt(src.v[0]), std::sqrt(src.v[1]), std::sqrt(src.v[2]), std::sqrt(src.v[3]) } };
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_FMA(Moss_Simd128f a, Moss_Simd128f b, Moss_Simd128f c) {
#if defined(__FMA__) || defined(MOSS_SIMD_AVX2)
    return _mm_fmadd_ps(a, b, c);
#elif defined(MOSS_SIMD_SSE)
    return _mm_add_ps(_mm_mul_ps(a, b), c);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfmadd_s(a, b, c); // (a * b) + c
#elif defined(MOSS_SIMD_NEON)
    return vmulq_f32(a, b);
#else
    return { { a.v[0] * b.v[0] + c.v[0], a.v[1] * b.v[1] + c.v[1], a.v[2] * b.v[2] + c.v[2], a.v[3] * b.v[3] + c.v[3] } };
#endif
}

MOSS_INLINE float Moss_Simd_f_Sum(Moss_Simd128f v) {
#if defined(MOSS_SIMD_SSE)
    // Deterministic (x + y) + (z + w)
    __m128 shuf = _mm_shuffle_ps(v, v, _MM_SHUFFLE(2, 3, 0, 1));
    __m128 sums = _mm_add_ps(v, shuf);
    shuf = _mm_movehl_ps(shuf, sums);
    return _mm_cvtss_f32(_mm_add_ss(sums, shuf));
#else
    float lanes[4];
    static_assert(sizeof(lanes) == sizeof(v), "SIMD register must contain four floats");
    memcpy(lanes, &v, sizeof(lanes));
    return (lanes[0] + lanes[1]) + (lanes[2] + lanes[3]);
#endif
}

MOSS_INLINE float Moss_Simd_f_Dot3(Moss_Simd128f a, Moss_Simd128f b) {
#if defined(MOSS_SIMD_SSE4_1)
    return _mm_cvtss_f32(_mm_dp_ps(a, b, 0x71));
#elif defined(MOSS_SIMD_SSE)
    __m128 mul = _mm_mul_ps(a, b);
    __m128 x = mul;
    __m128 y = _mm_shuffle_ps(mul, mul, _MM_SHUFFLE(1, 1, 1, 1));
    __m128 z = _mm_shuffle_ps(mul, mul, _MM_SHUFFLE(2, 2, 2, 2));
    return _mm_cvtss_f32(_mm_add_ss(_mm_add_ss(x, y), z));
#elif defined(MOSS_SIMD_LSX)
    __m128 mul = __lsx_vfmul_s(a, b);
    __m128i zeroed = __lsx_vinsgr2vr_w(reinterpret_cast<__m128i>(mul), 0, 3); // Zero lane 3 (W)
    return Moss_Simd_f_Sum(reinterpret_cast<__m128>(zeroed));
#elif defined(MOSS_SIMD_NEON)
    float32x4_t mul = vmulq_f32(a, b);
return vgetq_lane_f32(mul, 0) + vgetq_lane_f32(mul, 1) + vgetq_lane_f32(mul, 2);
#else
    float lhs[4], rhs[4];
    static_assert(sizeof(lhs) == sizeof(a) && sizeof(rhs) == sizeof(b), "128-bit float register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    return lhs[0] * rhs[0] + lhs[1] * rhs[1] + lhs[2] * rhs[2];
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Cmplt(Moss_Simd128f a, Moss_Simd128f b) {
    #if defined(MOSS_SIMD_SSE)
    return _mm_cmplt_ps(a, b);
#elif defined(MOSS_SIMD_LSX)
    return reinterpret_cast<__m128>(__lsx_vfcmp_clt_s(a, b));
#else
    float lhs[4], rhs[4];
    uint32_t mask[4];
    Moss_Simd128f result{};
    static_assert(sizeof(result) == sizeof(lhs), "128-bit float register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    for (int i = 0; i < 4; ++i) mask[i] = lhs[i] < rhs[i] ? UINT32_MAX : 0u;
    memcpy(&result, mask, sizeof(result));
    return result;
#endif
}
MOSS_INLINE int Moss_Simd_f_Movemask(Moss_Simd128f mask) {
#if defined(MOSS_SIMD_SSE)
    return _mm_movemask_ps(mask);
#elif defined(MOSS_SIMD_LSX)
    __m128i m = __lsx_vmskltz_w(reinterpret_cast<__m128i>(mask));
    return __lsx_vpickve2gr_wu(m, 0) & 0xF;
#elif defined(MOSS_SIMD_NEON)
    uint32x4_t input = vreinterpretq_u32_f32(mask);
    uint32x4_t high_bits = vshrq_n_u32(input, 31);
    const int32x4_t shifts = { 0, 1, 2, 3 };
    return static_cast<int>(vaddvq_u32(vshlq_u32(high_bits, shifts)));
#else
    return 0;
#endif
}
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Blend(Moss_Simd128f a, Moss_Simd128f b, Moss_Simd128f mask) {
#if defined(MOSS_SIMD_SSE4_1)
    return _mm_blendv_ps(a, b, mask);
#elif defined(MOSS_SIMD_SSE)
    // SSE2 bitwise select using sign bit of mask
    __m128i m = _mm_srai_epi32(_mm_castps_si128(mask), 31);
    __m128 fm = _mm_castsi128_ps(m);
    return _mm_or_ps(_mm_and_ps(fm, b), _mm_andnot_ps(fm, a));
#elif defined(MOSS_SIMD_LSX)
    // Expand sign bit across all 32 bits per lane, then bitwise select
    __m128i full_mask = __lsx_vsrai_w(reinterpret_cast<__m128i>(mask), 31);
    __m128i res = __lsx_vbitsel_v(reinterpret_cast<__m128i>(a), reinterpret_cast<__m128i>(b), full_mask);
    return reinterpret_cast<__m128>(res);
#elif defined(MOSS_SIMD_NEON)
    // Selects b where mask bit is 1, a where mask bit is 0 (matches SSE _mm_blendv_ps)
    return vbslq_f32(vreinterpretq_u32_f32(mask), b, a);
#else
    return a;
#endif
}


MOSS_INLINE Moss_Simd128f Moss_Simd_f_Set(float x, float y, float z, float w){
#if defined(MOSS_SIMD_SSE)
    return _mm_set_ps(w, z, y, x);
#elif defined(MOSS_SIMD_LSX)
    __m128 r = { x, y, z, w };
    return r;
#elif defined(MOSS_SIMD_NEON)
    const float arr[4] = { x, y, z, w };
    return vld1q_f32(arr);
#else
    return { { x, y, z, w } };
#endif
}

// ============================================================================
// 32-Bit Integers (_i / 4 elements)
// ============================================================================
MOSS_INLINE Moss_Simd128i Moss_Simd_i_Set(int32_t x, int32_t y, int32_t z, int32_t w) {
#if defined(MOSS_SIMD_SSE)
    return _mm_set_epi32(w, z, y, x);
#elif defined(MOSS_SIMD_LSX)
    __m128i r = { x, y, z, w };
    return r;
#elif defined(MOSS_SIMD_NEON)
    const int32_t arr[4] = { x, y, z, w };
    return vld1q_s32(arr);
#else
    return { { x, y, z, w } };
#endif
}

// ============================================================================
// 64-Bit Floating Point / Doubles (_d / 2 elements per 128-bit register)
// ============================================================================
MOSS_INLINE Moss_Simd128d Moss_Simd_d_Set1(double v) {
#if defined(MOSS_SIMD_SSE)
    return _mm_set1_pd(v);
#elif defined(MOSS_SIMD_LSX)
    union { double d; int64_t i; } u = { v };
    return reinterpret_cast<__m128d>(__lsx_vreplgr2vr_d(u.i));
#elif defined(MOSS_SIMD_NEON)
    return vdupq_n_f64(v);
#else
    double lanes[2] = { v, v };
    Moss_Simd128d result{};
    static_assert(sizeof(result) == sizeof(lanes), "128-bit double register size mismatch");
    memcpy(&result, lanes, sizeof(result));
    return result;
#endif
}
MOSS_INLINE Moss_Simd128d Moss_Simd_d_Add(Moss_Simd128d a, Moss_Simd128d b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_add_pd(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfadd_d(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vaddq_f64(a, b);
#else
    double lhs[2], rhs[2], values[2];
    Moss_Simd128d result{};
    static_assert(sizeof(result) == sizeof(lhs), "128-bit double register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    for (int i = 0; i < 2; ++i) values[i] = lhs[i] + rhs[i];
    memcpy(&result, values, sizeof(result));
    return result;
#endif
}
MOSS_INLINE Moss_Simd128d Moss_Simd_d_Sub(Moss_Simd128d a, Moss_Simd128d b) {
#if defined(MOSS_SIMD_SSE)
     return _mm_sub_pd(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfsub_d(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vsubq_f64(a, b);
#else
    double lhs[2], rhs[2], values[2];
    Moss_Simd128d result{};
    static_assert(sizeof(result) == sizeof(lhs), "128-bit double register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    for (int i = 0; i < 2; ++i) values[i] = lhs[i] - rhs[i];
    memcpy(&result, values, sizeof(result));
    return result;
#endif
}
MOSS_INLINE Moss_Simd128d Moss_Simd_d_Mul(Moss_Simd128d a, Moss_Simd128d b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_mul_pd(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfmul_d(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vmulq_f64(a, b);
#else
    double lhs[2], rhs[2], values[2];
    Moss_Simd128d result{};
    static_assert(sizeof(result) == sizeof(lhs), "128-bit double register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    for (int i = 0; i < 2; ++i) values[i] = lhs[i] * rhs[i];
    memcpy(&result, values, sizeof(result));
    return result;
#endif 
}
MOSS_INLINE Moss_Simd128d Moss_Simd_d_Div(Moss_Simd128d a, Moss_Simd128d b) {
#if defined(MOSS_SIMD_SSE)
    return _mm_div_pd(a, b);
#elif defined(MOSS_SIMD_LSX)
    return __lsx_vfdiv_d(a, b);
#elif defined(MOSS_SIMD_NEON)
    return vdivq_f64(a, b);
#else
    double lhs[2], rhs[2], values[2];
    Moss_Simd128d result{};
    static_assert(sizeof(result) == sizeof(lhs), "128-bit double register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    for (int i = 0; i < 2; ++i) values[i] = lhs[i] / rhs[i];
    memcpy(&result, values, sizeof(result));
    return result;
#endif
}

// ============================================================================
// High-End Register Scales (256-Bit / AVX2 Variations)
// ============================================================================
MOSS_INLINE Moss_Simd256i Moss_Simd256_i_Add(Moss_Simd256i a, Moss_Simd256i b) {
#if defined(MOSS_SIMD_AVX2)
    return _mm256_add_epi32(a, b);
#elif defined(MOSS_SIMD_LASX)
    return __lasx_xvadd_w(a, b);
#elif defined(MOSS_SIMD_NEON)
    return { vaddq_s32(a.lo, b.lo), vaddq_s32(a.hi, b.hi) };
#else
    uint32_t lhs[8], rhs[8], values[8];
    Moss_Simd256i result{};

    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));

    for (int i = 0; i < 8; ++i)
        values[i] = lhs[i] + rhs[i];

    memcpy(&result, values, sizeof(result));
    return result;
#endif
}
MOSS_INLINE Moss_Simd256f Moss_Simd256_f_Add(Moss_Simd256f a, Moss_Simd256f b) {
#if defined(MOSS_SIMD_AVX2)
    return _mm256_add_ps(a, b);
#elif defined(MOSS_SIMD_LASX)
    return __lasx_xvfadd_s(a, b);
#elif defined(MOSS_SIMD_NEON)
    return { vaddq_f32(a.lo, b.lo), vaddq_f32(a.hi, b.hi) };
#else
    float lhs[8], rhs[8], values[8];
    Moss_Simd256f result{};
    static_assert(sizeof(result) == sizeof(lhs), "256-bit float register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    for (int i = 0; i < 8; ++i) values[i] = lhs[i] + rhs[i];
    memcpy(&result, values, sizeof(result));
    return result;
#endif
}
MOSS_INLINE Moss_Simd256d Moss_Simd256_d_Add(Moss_Simd256d a, Moss_Simd256d b) {
#if defined(MOSS_SIMD_AVX2)
    return _mm256_add_pd(a, b);
#elif defined(MOSS_SIMD_LASX)
    return __lasx_xvfadd_d(a, b);
#elif defined(MOSS_SIMD_NEON)
    return { vaddq_f64(a.lo, b.lo), vaddq_f64(a.hi, b.hi) };
#else
    double lhs[4], rhs[4], values[4];
    Moss_Simd256d result{};
    static_assert(sizeof(result) == sizeof(lhs), "256-bit double register size mismatch");
    memcpy(lhs, &a, sizeof(lhs));
    memcpy(rhs, &b, sizeof(rhs));
    for (int i = 0; i < 4; ++i) values[i] = lhs[i] + rhs[i];
    memcpy(&result, values, sizeof(result));
    return result;
#endif
}

template <unsigned I0, unsigned I1, unsigned I2, unsigned I3>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle(Moss_Simd128f inV0, Moss_Simd128f inV1) {
#if defined(MOSS_SIMD_SSE)
    if constexpr (I0 < 4 && I1 < 4 && I2 < 4 && I3 < 4) {
        return _mm_shuffle_ps(inV0, inV0, _MM_SHUFFLE(I3, I2, I1, I0));
    } else if constexpr (I0 >= 4 && I1 >= 4 && I2 >= 4 && I3 >= 4) {
        return _mm_shuffle_ps(inV1, inV1, _MM_SHUFFLE(I3 - 4, I2 - 4, I1 - 4, I0 - 4));
    } else if constexpr (I0 < 4 && I1 < 4 && I2 >= 4 && I3 >= 4) {
        return _mm_shuffle_ps(inV0, inV1, _MM_SHUFFLE(I3 - 4, I2 - 4, I1, I0));
    } else if constexpr (I0 >= 4 && I1 >= 4 && I2 < 4 && I3 < 4) {
        return _mm_shuffle_ps(inV1, inV0, _MM_SHUFFLE(I3, I2, I1 - 4, I0 - 4));
    } else {
        // Mixed cross-lane fallback (e.g., <0, 2, 4, 6> or <1, 3, 5, 7>)
        __m128 t0 = _mm_shuffle_ps(inV0, inV1, _MM_SHUFFLE(I2 & 3, I0 & 3, I2 & 3, I0 & 3));
        __m128 t1 = _mm_shuffle_ps(inV0, inV1, _MM_SHUFFLE(I3 & 3, I1 & 3, I3 & 3, I1 & 3));
        return _mm_unpacklo_ps(t0, t1);
    }

#elif defined(MOSS_USE_RVV)
    vfloat32m2_t combined = __riscv_vlmul_ext_v_f32m1_f32m2(inV0);
    combined = __riscv_vslideup_vx_f32m2(combined, __riscv_vlmul_ext_v_f32m1_f32m2(inV1), 4, 8);

    const uint32_t indices_raw[4] = { I0, I1, I2, I3 };
    const vuint32m1_t v_indices_m1 = __riscv_vle32_v_u32m1(indices_raw, 4);
    const vuint32m2_t v_indices_m2 = __riscv_vlmul_ext_v_u32m1_u32m2(v_indices_m1);

    const vfloat32m2_t gathered_m2 = __riscv_vrgather_vv_f32m2(combined, v_indices_m2, 4);
    return __riscv_vlmul_trunc_v_f32m2_f32m1(gathered_m2);

#elif defined(MOSS_SIMD_NEON)
    #if !defined(_MSC_VER) && (!defined(__GNUC__) || defined(__clang__) || __GNUC__ >= 12)
        return __builtin_shufflevector(inV0, inV1, I0, I1, I2, I3);
    #else
        float32x4_t ret;
        ret = vmovq_n_f32(vgetq_lane_f32(I0 >= 4 ? inV1 : inV0, I0 & 0b11));
        ret = vsetq_lane_f32(vgetq_lane_f32(I1 >= 4 ? inV1 : inV0, I1 & 0b11), ret, 1);
        ret = vsetq_lane_f32(vgetq_lane_f32(I2 >= 4 ? inV1 : inV0, I2 & 0b11), ret, 2);
        ret = vsetq_lane_f32(vgetq_lane_f32(I3 >= 4 ? inV1 : inV0, I3 & 0b11), ret, 3);
        return ret;
    #endif
#else
    // Portable fallback for SIMD backends without a dedicated shuffle path.
    float lanes[8];
    static_assert(sizeof(lanes) == sizeof(inV0) + sizeof(inV1), "SIMD input registers must be 128-bit");
    memcpy(lanes, &inV0, sizeof(inV0));
    memcpy(lanes + 4, &inV1, sizeof(inV1));
    return Moss_Simd_f_Set(lanes[I0], lanes[I1], lanes[I2], lanes[I3]);
#endif
}


MOSS_INLINE Moss_Simd128f Moss_Simd_Cast_i_to_f(Moss_Simd128i a) {
    Moss_Simd128f result{};
    static_assert(sizeof(result) == sizeof(a), "SIMD register sizes must match");
    memcpy(&result, &a, sizeof(result));
    return result;
}
MOSS_INLINE Moss_Simd128i Moss_Simd_Cast_f_to_i(Moss_Simd128f a) {
    Moss_Simd128i result{};
    static_assert(sizeof(result) == sizeof(a), "SIMD register sizes must match");
    memcpy(&result, &a, sizeof(result));
    return result;
}

// ============================================================================
// Integer Shuffle Wrapper (Bitcasts to Float Shuffle)
// ============================================================================
template <unsigned I0, unsigned I1, unsigned I2, unsigned I3>
MOSS_INLINE Moss_Simd128i Moss_Simd_i_Shuffle(Moss_Simd128i a, Moss_Simd128i b) {
    Moss_Simd128f fa = Moss_Simd_Cast_i_to_f(a);
    Moss_Simd128f fb = Moss_Simd_Cast_i_to_f(b);
    return Moss_Simd_Cast_f_to_i(Moss_Simd_f_Shuffle<I0, I1, I2, I3>(fa, fb));
}

// ============================================================================
// ARM NEON Specializations
// ============================================================================
#if defined(MOSS_SIMD_NEON)
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<0, 1, 2, 2>(Moss_Simd128f inV0, Moss_Simd128f) { return vcombine_f32(vget_low_f32(inV0), vdup_lane_f32(vget_high_f32(inV0), 0)); }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<0, 1, 3, 3>(Moss_Simd128f inV0, Moss_Simd128f) { return vcombine_f32(vget_low_f32(inV0), vdup_lane_f32(vget_high_f32(inV0), 1)); }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<0, 1, 2, 3>(Moss_Simd128f inV0, Moss_Simd128f) { return inV0; }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<1, 0, 3, 2>(Moss_Simd128f inV0, Moss_Simd128f) { return vcombine_f32(vrev64_f32(vget_low_f32(inV0)), vrev64_f32(vget_high_f32(inV0))); }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<2, 2, 1, 0>(Moss_Simd128f inV0, Moss_Simd128f) { return vcombine_f32(vdup_lane_f32(vget_high_f32(inV0), 0), vrev64_f32(vget_low_f32(inV0))); }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<2, 3, 0, 1>(Moss_Simd128f inV0, Moss_Simd128f) { return vcombine_f32(vget_high_f32(inV0), vget_low_f32(inV0)); }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<1, 2, 0, 0>(Moss_Simd128f inV0, Moss_Simd128f) { static const uint8x16_t table = MOSS_NEON_UINT8x16(0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x00, 0x01, 0x02, 0x03, 0x00, 0x01, 0x02, 0x03); return vreinterpretq_f32_u8(vqtbl1q_u8(vreinterpretq_u8_f32(inV0), table)); }
#endif // MOSS_SIMD_NEON

// ============================================================================
// RISC-V RVV Specializations
// ============================================================================
#if defined(MOSS_USE_RVV)
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<0, 1, 2, 3>(Moss_Simd128f inV0, Moss_Simd128f) { return inV0; }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<0, 1, 4, 5>(Moss_Simd128f inV0, Moss_Simd128f inV1) { return __riscv_vslideup_vx_f32m1(inV0, inV1, 2, 4); }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<1, 0, 3, 2>(Moss_Simd128f inV0, Moss_Simd128f) {
    const uint32_t indices_raw[4] = { 1, 0, 3, 2 };
    const vuint32m1_t indices = __riscv_vle32_v_u32m1(indices_raw, 4);
    return __riscv_vrgather_vv_f32m1(inV0, indices, 4);
}
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<2, 3, 0, 1>(Moss_Simd128f inV0, Moss_Simd128f) { vfloat32m1_t upper = __riscv_vslidedown_vx_f32m1(inV0, 2, 4); return __riscv_vslideup_vx_f32m1(upper, inV0, 2, 4); }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<2, 3, 6, 7>(Moss_Simd128f inV0, Moss_Simd128f inV1) { return __riscv_vslidedown_vx_f32m1_tu(inV1, inV0, 2, 2); }
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<4, 5, 6, 7>(Moss_Simd128f, Moss_Simd128f inV1) { return inV1; }

template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<0, 2, 4, 6>(Moss_Simd128f inV0, Moss_Simd128f inV1) {
    vfloat32m2_t combined = __riscv_vlmul_ext_v_f32m1_f32m2(inV0);
    combined = __riscv_vslideup_vx_f32m2(combined, __riscv_vlmul_ext_v_f32m1_f32m2(inV1), 4, 8);
    vuint64m2_t combined_u64 = __riscv_vreinterpret_v_u32m2_u64m2(__riscv_vreinterpret_v_f32m2_u32m2(combined));
    vuint32m1_t result = __riscv_vnsrl_wx_u32m1(combined_u64, 0, 4);
    return __riscv_vreinterpret_v_u32m1_f32m1(result);
}
template <>
MOSS_INLINE Moss_Simd128f Moss_Simd_f_Shuffle<1, 3, 5, 7>(Moss_Simd128f inV0, Moss_Simd128f inV1) {
    vfloat32m2_t combined = __riscv_vlmul_ext_v_f32m1_f32m2(inV0);
    combined = __riscv_vslideup_vx_f32m2(combined, __riscv_vlmul_ext_v_f32m1_f32m2(inV1), 4, 8);
    vuint64m2_t combined_u64 = __riscv_vreinterpret_v_u32m2_u64m2(__riscv_vreinterpret_v_f32m2_u32m2(combined));
    vuint32m1_t result = __riscv_vnsrl_wx_u32m1(combined_u64, 32, 4);
    return __riscv_vreinterpret_v_u32m1_f32m1(result);
}
#endif // MOSS_USE_RVV



// ============================================================================
// 1. Parallel Range Dispatcher (Splits 1D buffers across hardware threads)
// ============================================================================
template <typename Func>
inline void Moss_Simd_ParallelFor(size_t count, size_t min_elements_per_thread, Func&& func) {
    if (count == 0) return;

    const unsigned hw_threads = std::max(1u, std::thread::hardware_concurrency());
    const size_t max_useful_threads = (count + min_elements_per_thread - 1) / min_elements_per_thread;
    const size_t num_threads = std::min<size_t>(hw_threads, max_useful_threads);

    // Run directly on the calling thread if the workload is too small for thread overhead
    if (num_threads <= 1) { func(0, count); return; }

    const size_t chunk_size = (count + num_threads - 1) / num_threads;
    std::vector<std::future<void>> futures;
    futures.reserve(num_threads - 1);

    // Dispatch worker threads for chunks 0 .. (num_threads - 2)
    for (size_t t = 0; t < num_threads - 1; ++t) {
        const size_t start = t * chunk_size;
        const size_t end   = std::min(start + chunk_size, count);
        if (start >= end) break;

        futures.emplace_back(std::async(std::launch::async, [&func, start, end]() { func(start, end); }));
    }

    // Execute the final chunk on the calling thread so it doesn't sit idle
    const size_t last_start = (num_threads - 1) * chunk_size;
    if (last_start < count) { func(last_start, count); }

    // Wait for all worker threads to finish
    for (auto& f : futures) { f.get(); }
}

// ============================================================================
// 2. Example: Multithreaded + SIMD Array Operations
// ============================================================================

// Computes dst[i] = a[i] + b[i] across all CPU cores using 4-wide SIMD
inline void Moss_Simd_Parallel_AddFloatArray(float* dst, const float* a, const float* b, size_t count) {
    // Align chunk boundaries to multiples of 4 floats (16 bytes) to prevent false sharing & unaligned splits
    constexpr size_t kMinChunk = 4096;

    Moss_Simd_ParallelFor(count / 4, kMinChunk / 4, [=](size_t vec_start, size_t vec_end) {
        for (size_t i = vec_start; i < vec_end; ++i) {
            const size_t idx = i * 4;
            Moss_Simd128f va = Moss_Simd_f_LoadU(a + idx);
            Moss_Simd128f vb = Moss_Simd_f_LoadU(b + idx);
            Moss_Simd_f_StoreU(dst + idx, Moss_Simd_f_Add(va, vb));
        }
    });

    // Scalar cleanup for remaining 0..3 tail elements
    const size_t simd_end = (count / 4) * 4;
    for (size_t i = simd_end; i < count; ++i) {
        dst[i] = a[i] + b[i];
    }
}

// Computes dot product of two large float arrays in parallel
inline float Moss_Simd_Parallel_DotFloatArray(const float* a, const float* b, size_t count) {
    if (count == 0) return 0.0f;

    constexpr size_t kMinChunk = 4096;
    const size_t vec_count = count / 4;
    const unsigned hw_threads = std::max(1u, std::thread::hardware_concurrency());
    const size_t num_threads = std::min<size_t>(hw_threads, std::max<size_t>(1, vec_count / (kMinChunk / 4)));
    const size_t chunk_size = (vec_count + num_threads - 1) / num_threads;

    std::vector<std::future<float>> partial_sums;
    partial_sums.reserve(num_threads);

    for (size_t t = 0; t < num_threads; ++t) {
        const size_t start = t * chunk_size;
        const size_t end   = std::min(start + chunk_size, vec_count);
        if (start >= end) break;

        partial_sums.emplace_back(std::async(std::launch::async, [=]() -> float {
            Moss_Simd128f acc = Moss_Simd_f_Set1(0.0f);
            for (size_t i = start; i < end; ++i) {
                const size_t idx = i * 4;
                Moss_Simd128f va = Moss_Simd_f_LoadU(a + idx);
                Moss_Simd128f vb = Moss_Simd_f_LoadU(b + idx);
                acc = Moss_Simd_f_FMA(va, vb, acc);
            }
            return Moss_Simd_f_Sum(acc);
        }));
    }

    float total = 0.0f;
    for (auto& f : partial_sums) { total += f.get(); }

    // Add remaining 0..3 tail elements
    for (size_t i = vec_count * 4; i < count; ++i) { total += a[i] * b[i]; }

    return total;
}


MOSS_SUPPRESS_WARNINGS_END