#pragma once

#include <Arduino.h>
#include <math.h>

/**
 * AD8307SWRMeter
 * Encapsulates ADC sampling, voltage calibration, logarithmic voltage-to-power
 * conversion, SWR, and Return Loss computation for an AD8307-based
 * Sontheimer/Frederik directional coupler.
 *
 * Supports:
 * - ESP32 / ESP32-S3 (uses factory eFuse calibration via analogReadMilliVolts)
 * - Arduino Nano Every / ATmega4809 (uses 10-bit analogRead with selectable Vref)
 */
class AD8307_SWR_Power_Bridge {
public:
    struct Readings {
        float fwdVolts;
        float revVolts;
        float fwdPowerMW;
        float revPowerMW;
        float swr;
        float returnLossDB;
    };

#if defined(ARDUINO_ARCH_ESP32)
    /**
     * Constructor for ESP32 / ESP32-S3.
     * @param fwdPin   GPIO pin connected to Forward AD8307 output (prefer ADC1: GPIO 1–10)
     * @param revPin   GPIO pin connected to Reverse AD8307 output (prefer ADC1: GPIO 1–10)
     * @param samples  Number of ADC samples to average per reading
     * @param adcRef   Unused on ESP32 (kept for signature consistency; uses eFuse calibration)
     */
    AD8307SWRMeter(uint8_t fwdPin, uint8_t revPin, int samples = 16, float adcRef = 3.3f)
        : _fwdPin(fwdPin), _revPin(revPin), _samples(samples),
          _adcRef(adcRef), _slope(0.025f), _interceptDbm(-84.0f) {}

    /**
     * Initializes ESP32 ADC attenuation for 0–3.3V range.
     */
    inline void begin(float adcRef = -1.0f) {
        if (adcRef > 0.0f) {
            _adcRef = adcRef;
        }
        analogSetAttenuation(ADC_11db);
    }

#elif defined(ARDUINO_ARCH_MEGAAVR)
    /**
     * Constructor for Arduino Nano Every (ATmega4809).
     * @param fwdPin   Analog pin (e.g., A0) connected to Forward AD8307 output
     * @param revPin   Analog pin (e.g., A1) connected to Reverse AD8307 output
     * @param samples  Number of ADC samples to average per reading
     * @param adcRef   Actual reference voltage in Volts (default 4.3V for INTERNAL4V3)
     */
    AD8307_SWR_Power_Bridge(uint8_t fwdPin, uint8_t revPin, int samples = 16, float adcRef = 4.3f)
        : _fwdPin(fwdPin), _revPin(revPin), _samples(samples),
          _adcRef(adcRef), _slope(0.025f), _interceptDbm(-84.0f) {}

    /**
     * Initializes Nano Every internal ADC reference.
     * Pass adcRef to override the constructor value (e.g., 4.3f, 2.5f, or measured Vref).
     */
    inline void begin(float adcRef = -1.0f) {
        if (adcRef > 0.0f) {
            _adcRef = adcRef;
        }
        analogReference(INTERNAL4V3);
    }

#else
    #warning "AD8307SWRMeter: Architecture not explicitly defined; defaulting to 10-bit analogRead."
    AD8307SWRMeter(uint8_t fwdPin, uint8_t revPin, int samples = 16, float adcRef = 5.0f)
        : _fwdPin(fwdPin), _revPin(revPin), _samples(samples),
          _adcRef(adcRef), _slope(0.025f), _interceptDbm(-84.0f) {}

    inline void begin(float adcRef = -1.0f) {
        if (adcRef > 0.0f) {
            _adcRef = adcRef;
        }
    }
#endif

    /**
     * Sets custom slope (V/dB) and intercept (dBm) calibration constants.
     */
    inline void setCalibration(float slope, float interceptDbm) {
        _slope = slope;
        _interceptDbm = interceptDbm;
    }

    /**
     * Reads the ADC pins, converts to linear power, and calculates SWR & Return Loss.
     */
    inline Readings update() {
        Readings r;
        r.fwdVolts = readCalibratedVoltage(_fwdPin);
        r.revVolts = readCalibratedVoltage(_revPin);

        r.fwdPowerMW = voltageToLinearPower(r.fwdVolts);
        r.revPowerMW = voltageToLinearPower(r.revVolts);

        r.swr = calculateSWR(r.fwdPowerMW, r.revPowerMW);
        r.returnLossDB = calculateReturnLoss(r.fwdPowerMW, r.revPowerMW);
        return r;
    }

    inline float voltageToLinearPower(float vOut) const {
        if (vOut <= 0.05f) {
            return 0.0f; // Noise floor cutout (~0V)
        }
        
        // P(dBm) = (Vout / Slope) + Intercept
        float dBm = (vOut / _slope) + _interceptDbm;
        
        // P(mW) = 10^(dBm / 10)
        return powf(10.0f, dBm / 10.0f);
    }

    inline float calculateSWR(float fwdPower, float revPower) const {
        if (fwdPower <= 0.001f) {
            return 1.0f; // No detected forward power
        }
        
        if (revPower < 0.0f) revPower = 0.0f;
        
        if (revPower >= fwdPower) {
            return 99.9f; // Infinite / high reflection limit
        }
        
        float gamma = sqrtf(revPower / fwdPower);
        float swr = (1.0f + gamma) / (1.0f - gamma);
        return (swr < 1.0f) ? 1.0f : swr;
    }

    /**
     * Calculates Return Loss (dB) given linear forward and reverse power values.
     * RL (dB) = 10 * log10(Pfwd / Prev)
     */
    inline float calculateReturnLoss(float fwdPower, float revPower) const {
        if (fwdPower <= 0.001f) {
            return 0.0f; // No forward power present
        }
        if (revPower <= 0.000001f) {
            return 99.9f; // Effectively zero reflection (perfect match limit)
        }
        
        float rl = 10.0f * log10f(fwdPower / revPower);
        return (rl < 0.0f) ? 0.0f : rl;
    }

private:
    uint8_t _fwdPin;
    uint8_t _revPin;
    int _samples;
    float _adcRef;
    float _slope;
    float _interceptDbm;

    inline float readCalibratedVoltage(uint8_t pin) const {
#if defined(ARDUINO_ARCH_ESP32)
        uint32_t mvAccum = 0;
        for (int i = 0; i < _samples; i++) {
            mvAccum += analogReadMilliVolts(pin);
        }
        float avgMv = static_cast<float>(mvAccum) / static_cast<float>(_samples);
        return avgMv / 1000.0f; // Convert mV to Volts
#else
        uint32_t rawAccum = 0;
        for (int i = 0; i < _samples; i++) {
            rawAccum += analogRead(pin);
        }
        float avgRaw = static_cast<float>(rawAccum) / static_cast<float>(_samples);
        return (avgRaw * _adcRef) / 1024.0f; // 10-bit ADC scaled by Vref
#endif
    }
};