/*
 * Filters.cpp
 *
 *  Created on: Feb 13, 2020
 *      Author: Yannick
 *
 *  Based on http://www.earlevel.com/main/2012/11/26/biquad-c-source-code/
 */

#include "Filters.h"

#include <math.h>


Biquad::Biquad(){
	type = BiquadType::lowpass;
	a0 = 1.0f;
	a1 = 0.0f;
	a2 = 0.0f;
	b1 = 0.0f;
	b2 = 0.0f;
	Fc = 0.5f;
	Q = 0.70710678f;
	peakGain = 0.0f;
	z1 = z2 = 0.0f;
}
Biquad::Biquad(BiquadType type, float Fc, float Q, float peakGainDB) {
    setBiquad(type, Fc, Q, peakGainDB);
}

Biquad::~Biquad() {
}

/**
 * Sets the frequency
 * Calculate as Fc = f/samplerate
 * Must be lower than 0.5
 */
void Biquad::setFc(float Fc) {
	Fc = clip<float,float>(Fc,0,0.5);
    this->Fc = Fc;
    calcBiquad();
}

float Biquad::getFc() const {
	return this->Fc;
}

/**
 * Changes Q value and recalculaes filter
 */
void Biquad::setQ(float Q) {
    this->Q = Q;
    calcBiquad();
}

float Biquad::getQ() const {
	return this->Q;
}

/**
 * Calculates one step of the filter and returns the output
 */
float Biquad::process(float in) {
	float out = in * a0 + z1;
    z1 = in * a1 + z2 - b1 * out;
    z2 = in * a2 - b2 * out;
    return out;
}

void Biquad::prime(float value) {
    // Steady-state initialization for Transposed Direct Form II lowpass
    // so output begins cleanly at `value` without startup ramp transients.
    z1 = value * (1.0f - a0);
    z2 = value * (a2 - b2);
}

void Biquad::setBiquad(BiquadType type, float Fc, float Q, float peakGainDB, bool resetState) {
	Fc = clip<float,float>(Fc,0,0.5);
    this->type = type;
    this->Q = Q;
    this->Fc = Fc;
    this->peakGain = peakGainDB;
    calcBiquad(resetState);
}

/*
 * Updates parameters and optionally resets the biquad state
 */
void Biquad::calcBiquad(bool resetState) {
	if (resetState) {
		z1 = 0.0f;
		z2 = 0.0f;
	}
    // Guard against Nyquist (Fc >= 0.5 -> tan(pi/2) blow-up), DC (Fc <= 0),
    // and non-finite inputs by falling back to unity passthrough.
    if (!__builtin_isfinite(Fc) || Fc <= 0.0f || Fc >= 0.5f) {
        a0 = 1.0f;
        a1 = 0.0f;
        a2 = 0.0f;
        b1 = 0.0f;
        b2 = 0.0f;
        return;
    }
    const float safeQ = (!__builtin_isfinite(Q) || Q < 0.01f) ? 0.01f : Q;
    float norm;
    float V = powf(10.0f, fabsf(peakGain) / 20.0f);
    float K = tanf((float)M_PI * Fc);
    const float invQ = 1.0f / safeQ;
    const float sqrt2 = 1.41421356f;
    switch (this->type) {
        case BiquadType::lowpass:
            norm = 1.0f / (1.0f + K * invQ + K * K);
            a0 = K * K * norm;
            a1 = 2.0f * a0;
            a2 = a0;
            b1 = 2.0f * (K * K - 1.0f) * norm;
            b2 = (1.0f - K * invQ + K * K) * norm;
            break;

        case BiquadType::highpass:
            norm = 1.0f / (1.0f + K * invQ + K * K);
            a0 = 1.0f * norm;
            a1 = -2.0f * a0;
            a2 = a0;
            b1 = 2.0f * (K * K - 1.0f) * norm;
            b2 = (1.0f - K * invQ + K * K) * norm;
            break;

        case BiquadType::bandpass:
            norm = 1.0f / (1.0f + K * invQ + K * K);
            a0 = K * invQ * norm;
            a1 = 0.0f;
            a2 = -a0;
            b1 = 2.0f * (K * K - 1.0f) * norm;
            b2 = (1.0f - K * invQ + K * K) * norm;
            break;

        case BiquadType::notch:
            norm = 1.0f / (1.0f + K * invQ + K * K);
            a0 = (1.0f + K * K) * norm;
            a1 = 2.0f * (K * K - 1.0f) * norm;
            a2 = a0;
            b1 = a1;
            b2 = (1.0f - K * invQ + K * K) * norm;
            break;

        case BiquadType::peak:
            if (peakGain >= 0.0f) {    // boost
                norm = 1.0f / (1.0f + invQ * K + K * K);
                a0 = (1.0f + V * invQ * K + K * K) * norm;
                a1 = 2.0f * (K * K - 1.0f) * norm;
                a2 = (1.0f - V * invQ * K + K * K) * norm;
                b1 = a1;
                b2 = (1.0f - invQ * K + K * K) * norm;
            }
            else {    // cut
                norm = 1.0f / (1.0f + V * invQ * K + K * K);
                a0 = (1.0f + invQ * K + K * K) * norm;
                a1 = 2.0f * (K * K - 1.0f) * norm;
                a2 = (1.0f - invQ * K + K * K) * norm;
                b1 = a1;
                b2 = (1.0f - V * invQ * K + K * K) * norm;
            }
            break;
        case BiquadType::lowshelf:
            if (peakGain >= 0.0f) {    // boost
                norm = 1.0f / (1.0f + sqrt2 * K + K * K);
                a0 = (1.0f + sqrtf(2.0f * V) * K + V * K * K) * norm;
                a1 = 2.0f * (V * K * K - 1.0f) * norm;
                a2 = (1.0f - sqrtf(2.0f * V) * K + V * K * K) * norm;
                b1 = 2.0f * (K * K - 1.0f) * norm;
                b2 = (1.0f - sqrt2 * K + K * K) * norm;
            }
            else {    // cut
                norm = 1.0f / (1.0f + sqrtf(2.0f * V) * K + V * K * K);
                a0 = (1.0f + sqrt2 * K + K * K) * norm;
                a1 = 2.0f * (K * K - 1.0f) * norm;
                a2 = (1.0f - sqrt2 * K + K * K) * norm;
                b1 = 2.0f * (V * K * K - 1.0f) * norm;
                b2 = (1.0f - sqrtf(2.0f * V) * K + V * K * K) * norm;
            }
            break;
        case BiquadType::highshelf:
            if (peakGain >= 0.0f) {    // boost
                norm = 1.0f / (1.0f + sqrt2 * K + K * K);
                a0 = (V + sqrtf(2.0f * V) * K + K * K) * norm;
                a1 = 2.0f * (K * K - V) * norm;
                a2 = (V - sqrtf(2.0f * V) * K + K * K) * norm;
                b1 = 2.0f * (K * K - 1.0f) * norm;
                b2 = (1.0f - sqrt2 * K + K * K) * norm;
            }
            else {    // cut
                norm = 1.0f / (V + sqrtf(2.0f * V) * K + K * K);
                a0 = (1.0f + sqrt2 * K + K * K) * norm;
                a1 = 2.0f * (K * K - 1.0f) * norm;
                a2 = (1.0f - sqrt2 * K + K * K) * norm;
                b1 = 2.0f * (K * K - V) * norm;
                b2 = (V - sqrtf(2.0f * V) * K + K * K) * norm;
            }
            break;
    }

    return;
}
