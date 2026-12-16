#include <Moss/Moss_stdinc.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <new>

#if defined(_WIN32)
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #include <windows.h>
    #include <bcrypt.h>
#elif defined(__APPLE__)
    #include <Security/Security.h>
#elif defined(__linux__)
    #include <cerrno>
    #include <fcntl.h>
    #include <sys/random.h>
    #include <sys/types.h>
    #include <unistd.h>
#endif

/*
 * The public API is C-style. The implementation is C++17 and intentionally
 * keeps its implementation details private to this translation unit.
 */
struct Moss_RandomGenerator {
    Moss_RandomAlgorithm algorithm;
    uint64_t words[8];
    uint32_t auxiliary[4];
    uint32_t has_normal_spare;
    double normal_spare;
};

namespace {

static const uint64_t MOSS_SPLITMIX_INCREMENT = UINT64_C(0x9E3779B97F4A7C15);
static const uint64_t MOSS_STREAM_SALT = UINT64_C(0xA0761D6478BD642F);
static const uint64_t MOSS_SIGN_BIT = UINT64_C(0x8000000000000000);

uint64_t rotate_left64(uint64_t value, unsigned int shift) {
    return (value << shift) | (value >> (64u - shift));
}

uint64_t splitmix64_next(uint64_t* state) {
    uint64_t value = (*state += MOSS_SPLITMIX_INCREMENT);
    value = (value ^ (value >> 30u)) * UINT64_C(0xBF58476D1CE4E5B9);
    value = (value ^ (value >> 27u)) * UINT64_C(0x94D049BB133111EB);
    return value ^ (value >> 31u);
}

uint64_t mix64(uint64_t value) {
    value = (value ^ (value >> 30u)) * UINT64_C(0xBF58476D1CE4E5B9);
    value = (value ^ (value >> 27u)) * UINT64_C(0x94D049BB133111EB);
    return value ^ (value >> 31u);
}

uint64_t stable_hash(const char* text) {
    uint64_t hash = UINT64_C(14695981039346656037);
    const unsigned char* cursor = reinterpret_cast<const unsigned char*>(text);
    while (*cursor != 0u) {
        hash ^= static_cast<uint64_t>(*cursor++);
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

bool valid_algorithm(Moss_RandomAlgorithm algorithm) {
    return algorithm == Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PCG32 ||
           algorithm == Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_XOSHIRO256SS ||
           algorithm == Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PHILOX4X32_10 ||
           algorithm == Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_SPLITMIX64;
}

uint32_t pcg32_next(Moss_RandomGenerator* generator) {
    const uint64_t old_state = generator->words[0];
    generator->words[0] = old_state * UINT64_C(6364136223846793005) + generator->words[1];

    const uint32_t shifted = static_cast<uint32_t>(((old_state >> 18u) ^ old_state) >> 27u);
    const uint32_t rotation = static_cast<uint32_t>(old_state >> 59u);
    return (shifted >> rotation) | (shifted << ((0u - rotation) & 31u));
}

uint64_t xoshiro256ss_next(Moss_RandomGenerator* generator) {
    uint64_t* state = generator->words;
    const uint64_t result = rotate_left64(state[1] * 5u, 7u) * 9u;
    const uint64_t temporary = state[1] << 17u;

    state[2] ^= state[0];
    state[3] ^= state[1];
    state[1] ^= state[2];
    state[0] ^= state[3];
    state[2] ^= temporary;
    state[3] = rotate_left64(state[3], 45u);
    return result;
}

void philox_generate_block(
    const uint32_t counter_in[4],
    const uint32_t key_in[2],
    uint32_t output[4]
) {
    const uint32_t multiplier0 = UINT32_C(0xD2511F53);
    const uint32_t multiplier1 = UINT32_C(0xCD9E8D57);
    const uint32_t Weyl0 = UINT32_C(0x9E3779B9);
    const uint32_t Weyl1 = UINT32_C(0xBB67AE85);

    uint32_t counter[4] = { counter_in[0], counter_in[1], counter_in[2], counter_in[3] };
    uint32_t key[2] = { key_in[0], key_in[1] };

    for (unsigned int round = 0; round < 10u; ++round) {
        const uint64_t product0 = static_cast<uint64_t>(multiplier0) * counter[0];
        const uint64_t product1 = static_cast<uint64_t>(multiplier1) * counter[2];
        const uint32_t high0 = static_cast<uint32_t>(product0 >> 32u);
        const uint32_t low0 = static_cast<uint32_t>(product0);
        const uint32_t high1 = static_cast<uint32_t>(product1 >> 32u);
        const uint32_t low1 = static_cast<uint32_t>(product1);

        const uint32_t next_counter[4] = {
            high1 ^ counter[1] ^ key[0],
            low1,
            high0 ^ counter[3] ^ key[1],
            low0
        };

        counter[0] = next_counter[0];
        counter[1] = next_counter[1];
        counter[2] = next_counter[2];
        counter[3] = next_counter[3];
        key[0] += Weyl0;
        key[1] += Weyl1;
    }

    output[0] = counter[0];
    output[1] = counter[1];
    output[2] = counter[2];
    output[3] = counter[3];
}

void philox_increment_counter(Moss_RandomGenerator* generator) {
    for (unsigned int i = 0; i < 4u; ++i) {
        generator->auxiliary[i] += 1u;
        if (generator->auxiliary[i] != 0u)
            break;
    }
}

uint32_t philox_next_u32(Moss_RandomGenerator* generator) {
    if (generator->words[5] >= 4u) {
        uint32_t counter[4];
        uint32_t key[2];
        uint32_t block[4];

        key[0] = static_cast<uint32_t>(generator->words[0]);
        key[1] = static_cast<uint32_t>(generator->words[0] >> 32u);
        counter[0] = generator->auxiliary[0];
        counter[1] = generator->auxiliary[1];
        counter[2] = generator->auxiliary[2];
        counter[3] = generator->auxiliary[3];

        philox_generate_block(counter, key, block);
        generator->words[1] = static_cast<uint64_t>(block[0]) |
                              (static_cast<uint64_t>(block[1]) << 32u);
        generator->words[2] = static_cast<uint64_t>(block[2]) |
                              (static_cast<uint64_t>(block[3]) << 32u);
        generator->words[5] = 0u;
        philox_increment_counter(generator);
    }

    const uint32_t lane = static_cast<uint32_t>(generator->words[5]++);
    if (lane < 2u)
        return static_cast<uint32_t>(generator->words[1] >> (lane * 32u));
    return static_cast<uint32_t>(generator->words[2] >> ((lane - 2u) * 32u));
}

void seed_generator(Moss_RandomGenerator* generator, uint64_t seed, uint64_t sequence) {
    std::memset(generator->words, 0, sizeof(generator->words));
    std::memset(generator->auxiliary, 0, sizeof(generator->auxiliary));
    generator->has_normal_spare = 0u;
    generator->normal_spare = 0.0;

    switch (generator->algorithm) {
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PCG32:
            generator->words[0] = 0u;
            generator->words[1] = (sequence << 1u) | 1u;
            (void)pcg32_next(generator);
            generator->words[0] += seed;
            (void)pcg32_next(generator);
            break;

        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_XOSHIRO256SS: {
            uint64_t state = seed;
            for (unsigned int i = 0; i < 4u; ++i)
                generator->words[i] = splitmix64_next(&state);
            if ((generator->words[0] | generator->words[1] |
                 generator->words[2] | generator->words[3]) == 0u)
                generator->words[0] = 1u;
            break;
        }

        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PHILOX4X32_10:
            generator->words[0] = seed;
            generator->words[5] = 4u; /* No cached output block yet. */
            break;

        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_SPLITMIX64:
            generator->words[0] = seed;
            break;

        default:
            break;
    }
}

uint32_t next_u32_internal(Moss_RandomGenerator* generator) {
    switch (generator->algorithm) {
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PCG32:
            return pcg32_next(generator);
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_XOSHIRO256SS:
            return static_cast<uint32_t>(xoshiro256ss_next(generator) >> 32u);
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PHILOX4X32_10:
            return philox_next_u32(generator);
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_SPLITMIX64:
            return static_cast<uint32_t>(splitmix64_next(&generator->words[0]) >> 32u);
        default:
            return 0u;
    }
}

uint64_t next_u64_internal(Moss_RandomGenerator* generator) {
    switch (generator->algorithm) {
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_XOSHIRO256SS:
            return xoshiro256ss_next(generator);
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_SPLITMIX64:
            return splitmix64_next(&generator->words[0]);
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PCG32:
        case Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PHILOX4X32_10:
            return (static_cast<uint64_t>(next_u32_internal(generator)) << 32u) |
                   static_cast<uint64_t>(next_u32_internal(generator));
        default:
            return 0u;
    }
}

uint64_t uniform_below(Moss_RandomGenerator* generator, uint64_t bound) {
    if (bound == 0u)
        return next_u64_internal(generator); /* Full 64-bit range. */

    const uint64_t threshold = (static_cast<uint64_t>(0u) - bound) % bound;
    for (;;) {
        const uint64_t value = next_u64_internal(generator);
        if (value >= threshold)
            return value % bound;
    }
}

double unit_double(Moss_RandomGenerator* generator) {
    return static_cast<double>(next_u64_internal(generator) >> 11u) *
           (1.0 / 9007199254740992.0);
}

float unit_float(Moss_RandomGenerator* generator) {
    return static_cast<float>(next_u32_internal(generator) >> 8u) *
           (1.0f / 16777216.0f);
}

#if defined(__linux__)
Moss_RandomStatus fill_from_urandom(uint8_t* output, size_t size) {
    int flags = O_RDONLY;
#ifdef O_CLOEXEC
    flags |= O_CLOEXEC;
#endif
    const int descriptor = ::open("/dev/urandom", flags);
    if (descriptor < 0)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_SYSTEM_FAILURE;

    size_t offset = 0u;
    while (offset < size) {
        const ssize_t amount = ::read(descriptor, output + offset, size - offset);
        if (amount > 0) {
            offset += static_cast<size_t>(amount);
            continue;
        }
        if (amount < 0 && errno == EINTR)
            continue;
        ::close(descriptor);
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_SYSTEM_FAILURE;
    }

    ::close(descriptor);
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}
#endif

} /* namespace */

extern "C" {

Moss_RandomStatus Moss_RandomSystemEntropyBytes(void* destination, size_t size) {
    if (size == 0u)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
    if (destination == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;

    uint8_t* output = static_cast<uint8_t*>(destination);

#if defined(_WIN32)
    size_t offset = 0u;
    while (offset < size) {
        const size_t remaining = size - offset;
        const ULONG chunk = static_cast<ULONG>(
            remaining > static_cast<size_t>((std::numeric_limits<ULONG>::max)())
                ? (std::numeric_limits<ULONG>::max)()
                : remaining);

        const NTSTATUS status = BCryptGenRandom(
            nullptr,
            output + offset,
            chunk,
            BCRYPT_USE_SYSTEM_PREFERRED_RNG);
        if (status < 0)
            return Moss_RandomStatus::MOSS_RANDOM_STATUS_SYSTEM_FAILURE;
        offset += static_cast<size_t>(chunk);
    }
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;

#elif defined(__APPLE__)
    const size_t max_chunk = 1024u * 1024u;
    size_t offset = 0u;
    while (offset < size) {
        const size_t remaining = size - offset;
        const size_t chunk = remaining > max_chunk ? max_chunk : remaining;
        if (SecRandomCopyBytes(kSecRandomDefault, chunk, output + offset) != errSecSuccess)
            return Moss_RandomStatus::MOSS_RANDOM_STATUS_SYSTEM_FAILURE;
        offset += chunk;
    }
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;

#elif defined(__linux__)
    size_t offset = 0u;
    const size_t max_chunk = 256u * 1024u;
    while (offset < size) {
        const size_t remaining = size - offset;
        const size_t chunk = remaining > max_chunk ? max_chunk : remaining;
        const ssize_t amount = ::getrandom(output + offset, chunk, 0);
        if (amount > 0) {
            offset += static_cast<size_t>(amount);
            continue;
        }
        if (amount < 0 && errno == EINTR)
            continue;
        if (amount < 0 && errno == ENOSYS)
            return fill_from_urandom(output + offset, size - offset);
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_SYSTEM_FAILURE;
    }
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;

#else
    (void)output;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_UNSUPPORTED;
#endif
}

Moss_RandomStatus Moss_RandomSecureBytes(void* destination, size_t size) {
    return Moss_RandomSystemEntropyBytes(destination, size);
}

Moss_RandomStatus Moss_RandomTrueBytes(
    const Moss_RandomTrueProvider* provider,
    void* destination,
    size_t size
) {
    if (size == 0u)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
    if (provider == nullptr || provider->fill_bytes == nullptr || destination == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    return provider->fill_bytes(provider->user_data, destination, size);
}

Moss_RandomStatus Moss_RandomGetSystemSeed(uint64_t* out_seed) {
    if (out_seed == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    uint64_t seed = 0u;
    const Moss_RandomStatus status = Moss_RandomSystemEntropyBytes(&seed, sizeof(seed));
    if (status == Moss_RandomStatus::MOSS_RANDOM_STATUS_OK)
        *out_seed = seed;
    return status;
}

Moss_RandomStatus Moss_RandomCreate(
    Moss_RandomAlgorithm algorithm,
    uint64_t seed,
    uint64_t sequence,
    Moss_RandomGenerator** out_generator
) {
    if (out_generator == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    *out_generator = nullptr;
    if (!valid_algorithm(algorithm))
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;

    Moss_RandomGenerator* generator = new (std::nothrow) Moss_RandomGenerator;
    if (generator == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OUT_OF_MEMORY;

    std::memset(generator, 0, sizeof(*generator));
    generator->algorithm = algorithm;
    seed_generator(generator, seed, sequence);
    *out_generator = generator;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomCreateFromSystemEntropy(
    Moss_RandomAlgorithm algorithm,
    uint64_t sequence,
    Moss_RandomGenerator** out_generator
) {
    uint64_t seed = 0u;
    Moss_RandomStatus status;
    if (out_generator == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    *out_generator = nullptr;
    status = Moss_RandomGetSystemSeed(&seed);
    if (status != Moss_RandomStatus::MOSS_RANDOM_STATUS_OK)
        return status;
    return Moss_RandomCreate(algorithm, seed, sequence, out_generator);
}

uint64_t Moss_RandomDeriveSeed(uint64_t master_seed, uint64_t stream_id) {
    return mix64(master_seed ^ mix64(stream_id + MOSS_SPLITMIX_INCREMENT));
}

Moss_RandomStatus Moss_RandomCreateStream(
    Moss_RandomAlgorithm algorithm,
    uint64_t master_seed,
    uint64_t stream_id,
    Moss_RandomGenerator** out_generator
) {
    const uint64_t seed = Moss_RandomDeriveSeed(master_seed, stream_id);
    const uint64_t sequence = Moss_RandomDeriveSeed(master_seed, stream_id ^ MOSS_STREAM_SALT);
    return Moss_RandomCreate(algorithm, seed, sequence, out_generator);
}

Moss_RandomStatus Moss_RandomCreateNamedStream(
    Moss_RandomAlgorithm algorithm,
    uint64_t master_seed,
    const char* stream_name,
    Moss_RandomGenerator** out_generator
) {
    if (stream_name == nullptr || stream_name[0] == '\0')
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    return Moss_RandomCreateStream(algorithm, master_seed, stable_hash(stream_name), out_generator);
}

void Moss_RandomDestroy(Moss_RandomGenerator* generator) {
    delete generator;
}

Moss_RandomStatus Moss_RandomReseed(
    Moss_RandomGenerator* generator,
    uint64_t seed,
    uint64_t sequence
) {
    if (generator == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    seed_generator(generator, seed, sequence);
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomAlgorithm Moss_RandomGetAlgorithm(const Moss_RandomGenerator* generator) {
    if (generator == nullptr)
        return Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_INVALID;
    return generator->algorithm;
}

Moss_RandomStatus Moss_RandomNextU32(Moss_RandomGenerator* generator, uint32_t* out_value) {
    if (generator == nullptr || out_value == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    *out_value = next_u32_internal(generator);
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomNextU64(Moss_RandomGenerator* generator, uint64_t* out_value) {
    if (generator == nullptr || out_value == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    *out_value = next_u64_internal(generator);
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomGetState(
    const Moss_RandomGenerator* generator,
    Moss_RandomState* out_state
) {
    if (generator == nullptr || out_state == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;

    std::memset(out_state, 0, sizeof(*out_state));
    out_state->version = MOSS_RANDOM_STATE_VERSION;
    out_state->algorithm = static_cast<uint32_t>(generator->algorithm);
    std::memcpy(out_state->words, generator->words, sizeof(generator->words));
    std::memcpy(out_state->auxiliary, generator->auxiliary, sizeof(generator->auxiliary));
    out_state->has_normal_spare = generator->has_normal_spare;
    out_state->normal_spare = generator->normal_spare;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomSetState(
    Moss_RandomGenerator* generator,
    const Moss_RandomState* state
) {
    if (generator == nullptr || state == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    if (state->version != MOSS_RANDOM_STATE_VERSION ||
        state->algorithm != static_cast<uint32_t>(generator->algorithm) ||
        state->has_normal_spare > 1u ||
        !std::isfinite(state->normal_spare))
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_STATE;

    if (generator->algorithm == Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PCG32 &&
        (state->words[1] & 1u) == 0u)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_STATE;

    if (generator->algorithm == Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_XOSHIRO256SS &&
        (state->words[0] | state->words[1] | state->words[2] | state->words[3]) == 0u)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_STATE;

    if (generator->algorithm == Moss_RandomAlgorithm::MOSS_RANDOM_ALGORITHM_PHILOX4X32_10 &&
        state->words[5] > 4u)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_STATE;

    std::memcpy(generator->words, state->words, sizeof(generator->words));
    std::memcpy(generator->auxiliary, state->auxiliary, sizeof(generator->auxiliary));
    generator->has_normal_spare = state->has_normal_spare;
    generator->normal_spare = state->normal_spare;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomRangeU32(
    Moss_RandomGenerator* generator,
    uint32_t minimum,
    uint32_t maximum,
    uint32_t* out_value
) {
    if (generator == nullptr || out_value == nullptr || minimum > maximum)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    const uint64_t span = static_cast<uint64_t>(maximum) - minimum + 1u;
    *out_value = static_cast<uint32_t>(static_cast<uint64_t>(minimum) + uniform_below(generator, span));
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomRangeU64(
    Moss_RandomGenerator* generator,
    uint64_t minimum,
    uint64_t maximum,
    uint64_t* out_value
) {
    if (generator == nullptr || out_value == nullptr || minimum > maximum)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    const uint64_t span = maximum - minimum + 1u;
    *out_value = minimum + uniform_below(generator, span);
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomRangeI64(
    Moss_RandomGenerator* generator,
    int64_t minimum,
    int64_t maximum,
    int64_t* out_value
) {
    if (generator == nullptr || out_value == nullptr || minimum > maximum)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;

    const uint64_t ordered_min = static_cast<uint64_t>(minimum) ^ MOSS_SIGN_BIT;
    const uint64_t ordered_max = static_cast<uint64_t>(maximum) ^ MOSS_SIGN_BIT;
    const uint64_t span = ordered_max - ordered_min + 1u;
    const uint64_t ordered_value = ordered_min + uniform_below(generator, span);

    if (ordered_value >= MOSS_SIGN_BIT)
        *out_value = static_cast<int64_t>(ordered_value - MOSS_SIGN_BIT);
    else
        *out_value = (std::numeric_limits<int64_t>::min)() + static_cast<int64_t>(ordered_value);

    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomRangeI32(
    Moss_RandomGenerator* generator,
    int32_t minimum,
    int32_t maximum,
    int32_t* out_value
) {
    int64_t value = 0;
    if (out_value == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    const Moss_RandomStatus status = Moss_RandomRangeI64(
        generator, static_cast<int64_t>(minimum), static_cast<int64_t>(maximum), &value);
    if (status == Moss_RandomStatus::MOSS_RANDOM_STATUS_OK)
        *out_value = static_cast<int32_t>(value);
    return status;
}

Moss_RandomStatus Moss_RandomRangeFloat(
    Moss_RandomGenerator* generator,
    float minimum,
    float maximum,
    float* out_value
) {
    if (generator == nullptr || out_value == nullptr ||
        !std::isfinite(minimum) || !std::isfinite(maximum) || minimum > maximum)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    if (minimum == maximum) {
        *out_value = minimum;
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
    }
    const double unit = static_cast<double>(unit_float(generator));
    float value = static_cast<float>(static_cast<double>(minimum) * (1.0 - unit) +
                                     static_cast<double>(maximum) * unit);
    if (value >= maximum)
        value = std::nextafter(maximum, minimum);
    if (value < minimum)
        value = minimum;
    *out_value = value;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomRangeDouble(
    Moss_RandomGenerator* generator,
    double minimum,
    double maximum,
    double* out_value
) {
    if (generator == nullptr || out_value == nullptr ||
        !std::isfinite(minimum) || !std::isfinite(maximum) || minimum > maximum)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    if (minimum == maximum) {
        *out_value = minimum;
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
    }
    const double unit = unit_double(generator);
    double value = minimum * (1.0 - unit) + maximum * unit;
    if (value >= maximum)
        value = std::nextafter(maximum, minimum);
    if (value < minimum)
        value = minimum;
    *out_value = value;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomChance(
    Moss_RandomGenerator* generator,
    double probability,
    int* out_result
) {
    if (generator == nullptr || out_result == nullptr ||
        !std::isfinite(probability) || probability < 0.0 || probability > 1.0)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    *out_result = unit_double(generator) < probability ? 1 : 0;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomNormal(
    Moss_RandomGenerator* generator,
    double mean,
    double standard_deviation,
    double* out_value
) {
    if (generator == nullptr || out_value == nullptr ||
        !std::isfinite(mean) || !std::isfinite(standard_deviation) || standard_deviation < 0.0)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;

    if (standard_deviation == 0.0) {
        *out_value = mean;
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
    }

    if (generator->has_normal_spare != 0u) {
        generator->has_normal_spare = 0u;
        *out_value = mean + standard_deviation * generator->normal_spare;
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
    }

    double u1 = 0.0;
    do {
        u1 = unit_double(generator);
    } while (u1 <= (std::numeric_limits<double>::min)());
    const double u2 = unit_double(generator);
    const double radius = std::sqrt(-2.0 * std::log(u1));
    const double angle = 6.283185307179586476925286766559 * u2;
    const double z0 = radius * std::cos(angle);
    const double z1 = radius * std::sin(angle);

    generator->normal_spare = z1;
    generator->has_normal_spare = 1u;
    *out_value = mean + standard_deviation * z0;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomExponential(
    Moss_RandomGenerator* generator,
    double rate,
    double* out_value
) {
    if (generator == nullptr || out_value == nullptr ||
        !std::isfinite(rate) || rate <= 0.0)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    const double unit = unit_double(generator);
    *out_value = -std::log1p(-unit) / rate;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomWeightedIndex(
    Moss_RandomGenerator* generator,
    const double* weights,
    size_t count,
    size_t* out_index
) {
    if (generator == nullptr || weights == nullptr || out_index == nullptr || count == 0u)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;

    double total = 0.0;
    for (size_t i = 0u; i < count; ++i) {
        if (!std::isfinite(weights[i]) || weights[i] < 0.0)
            return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
        total += weights[i];
        if (!std::isfinite(total))
            return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    }
    if (total <= 0.0)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;

    const double selection = unit_double(generator) * total;
    double cumulative = 0.0;
    for (size_t i = 0u; i < count; ++i) {
        cumulative += weights[i];
        if (selection < cumulative) {
            *out_index = i;
            return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
        }
    }

    *out_index = count - 1u;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomChooseIndex(
    Moss_RandomGenerator* generator,
    size_t count,
    size_t* out_index
) {
    if (generator == nullptr || out_index == nullptr || count == 0u)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    if (count > static_cast<size_t>((std::numeric_limits<uint64_t>::max)()))
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    *out_index = static_cast<size_t>(uniform_below(generator, static_cast<uint64_t>(count)));
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

Moss_RandomStatus Moss_RandomShuffle(
    Moss_RandomGenerator* generator,
    void* elements,
    size_t count,
    size_t element_size
) {
    if (generator == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;
    if (count <= 1u)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
    if (elements == nullptr || element_size == 0u ||
        count > (std::numeric_limits<size_t>::max)() / element_size)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_INVALID_ARGUMENT;

    unsigned char* bytes = static_cast<unsigned char*>(elements);
    unsigned char* temporary = new (std::nothrow) unsigned char[element_size];
    if (temporary == nullptr)
        return Moss_RandomStatus::MOSS_RANDOM_STATUS_OUT_OF_MEMORY;

    for (size_t i = count; i > 1u; --i) {
        const size_t selected = static_cast<size_t>(uniform_below(generator, static_cast<uint64_t>(i)));
        unsigned char* left = bytes + ((i - 1u) * element_size);
        unsigned char* right = bytes + (selected * element_size);
        if (left != right) {
            std::memcpy(temporary, left, element_size);
            std::memcpy(left, right, element_size);
            std::memcpy(right, temporary, element_size);
        }
    }

    delete[] temporary;
    return Moss_RandomStatus::MOSS_RANDOM_STATUS_OK;
}

} /* extern "C" */
