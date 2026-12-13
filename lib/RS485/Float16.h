#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

// Float16: half-precision (IEEE 754) conversions for RS485 sensor data.
//
// The V5 comp code sends offsets and expects readings as float16 in real units.
// Each sensor's registers use their own count scale, so each sensor type
// (Optical.h, Temperature.h) has its own toRegister / fromRegister.
//
//   float16:  [sign 1 bit][exponent  5 bits][fraction 10 bits]
//   float32:  [sign 1 bit][exponent  8 bits][fraction 23 bits]
//
// Rounding matches floatToFloat16Bits / float16BitsToFloat in the comp code
// (Override-Brain Communicator.cpp), so both sides agree bit for bit.
namespace Float16 {

    // ---- float16 bit layout ----
    constexpr uint16_t SIGN_BIT       = 0x8000;
    constexpr uint16_t INFINITY_BITS  = 0x7C00;   // exponent all ones, fraction zero
    constexpr uint16_t NAN_BITS       = 0x7E00;   // exponent all ones, fraction non-zero
    constexpr int      EXPONENT_ONES  = 0x1F;     // exponent value used by infinity / NaN
    constexpr int      FLOAT16_BIAS   = 15;
    constexpr int      FLOAT32_BIAS   = 127;

    // ---- uint16_t values ----
    // An unused offset or invalid reading
    constexpr uint16_t UNUSED_REGISTER = 0xFFFF;


    // Shift right by `shift` bits, rounding to nearest (a tie rounds to even).
    inline uint32_t shiftRightRounded(uint32_t value, int shift) {
        const uint32_t kept    = value >> shift;
        const uint32_t dropped = value & ((1u << shift) - 1);
        const uint32_t halfway = 1u << (shift - 1);

        const bool roundUp = dropped > halfway || (dropped == halfway && (kept & 1));
        return roundUp ? kept + 1 : kept;
    }


    // float -> float16 bits
    inline uint16_t fromFloat(float value) {
        uint32_t bits;
        std::memcpy(&bits, &value, sizeof(bits));

        const uint16_t sign     = static_cast<uint16_t>((bits >> 16) & SIGN_BIT);
        const int      exponent = static_cast<int>((bits >> 23) & 0xFF);
        const uint32_t fraction = bits & 0x7FFFFF;

        // Infinity or NaN stays infinity or NaN
        if (exponent == 0xFF) {
            return static_cast<uint16_t>(sign | (fraction == 0 ? INFINITY_BITS : NAN_BITS));
        }

        const int halfExponent = exponent - FLOAT32_BIAS + FLOAT16_BIAS;

        // Too large for float16: infinity
        if (halfExponent >= EXPONENT_ONES) {
            return static_cast<uint16_t>(sign | INFINITY_BITS);
        }

        // Too small for a normal float16: subnormal, or zero
        if (halfExponent <= 0) {
            if (halfExponent < -10) {
                return sign;   // rounds to zero
            }

            const uint32_t mantissa = fraction | 0x800000;   // restore the hidden leading 1
            return static_cast<uint16_t>(sign | shiftRightRounded(mantissa, 14 - halfExponent));
        }

        // Normal number: keep the top 10 fraction bits, rounded.
        // If rounding overflows the fraction, the carry moves into the exponent,
        // which is the correct result (the fields sit next to each other).
        const uint32_t halfFraction = shiftRightRounded(fraction, 13);
        return static_cast<uint16_t>(sign | ((static_cast<uint32_t>(halfExponent) << 10) + halfFraction));
    }


    // float -> float16 bits, truncating: the fraction bits that don't fit are
    // dropped instead of rounded, so the result always moves toward zero.
    // Error is under one float16 step (e.g. < 1 mm for 1024-2048 mm).
    inline uint16_t fromFloatTruncate(float value) {
        uint32_t bits;
        std::memcpy(&bits, &value, sizeof(bits));

        const uint16_t sign     = static_cast<uint16_t>((bits >> 16) & SIGN_BIT);
        const int      exponent = static_cast<int>((bits >> 23) & 0xFF);
        const uint32_t fraction = bits & 0x7FFFFF;

        // Infinity or NaN stays infinity or NaN
        if (exponent == 0xFF) {
            return static_cast<uint16_t>(sign | (fraction == 0 ? INFINITY_BITS : NAN_BITS));
        }

        const int halfExponent = exponent - FLOAT32_BIAS + FLOAT16_BIAS;

        // Too large for float16: infinity
        if (halfExponent >= EXPONENT_ONES) {
            return static_cast<uint16_t>(sign | INFINITY_BITS);
        }

        // Too small for a normal float16: subnormal, or zero
        if (halfExponent <= 0) {
            if (halfExponent < -10) {
                return sign;   // truncates to zero
            }

            const uint32_t mantissa = fraction | 0x800000;   // restore the hidden leading 1
            return static_cast<uint16_t>(sign | (mantissa >> (14 - halfExponent)));
        }

        // Normal number: keep the top 10 fraction bits, drop the rest
        const uint32_t halfFraction = fraction >> 13;
        return static_cast<uint16_t>(sign | (static_cast<uint32_t>(halfExponent) << 10) | halfFraction);
    }


    // float16 bits -> float
    inline float toFloat(uint16_t bits) {
        const float    sign     = (bits & SIGN_BIT) ? -1.0f : 1.0f;
        const int      exponent = (bits >> 10) & EXPONENT_ONES;
        const uint32_t fraction = bits & 0x3FF;

        // Infinity or NaN
        if (exponent == EXPONENT_ONES) {
            if (fraction != 0) {
                return std::numeric_limits<float>::quiet_NaN();
            }
            return sign * std::numeric_limits<float>::infinity();
        }

        // Zero or subnormal: fraction * 2^-24
        if (exponent == 0) {
            return sign * std::ldexp(static_cast<float>(fraction), -24);
        }

        // Normal: (1024 + fraction) * 2^(exponent - 25)
        return sign * std::ldexp(static_cast<float>(1024 + fraction), exponent - 25);
    }
}
