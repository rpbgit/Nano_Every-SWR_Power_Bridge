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
        : _fwdPin(fwdPin)
        , _revPin(revPin)
        , _samples(samples)
        , _adcRef(adcRef)
        , _slope(0.025f)
        , _interceptDbm(-84.0f)
    {
    }

    /**
     * Initializes ESP32 ADC attenuation for 0–3.3V range.
     */
    inline void begin(float adcRef = -1.0f)
    {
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
     * The ADC reference voltage is set in begin(), together with the reference selection.
     */
    AD8307_SWR_Power_Bridge(uint8_t fwdPin, uint8_t revPin)
        : _fwdPin(fwdPin)
        , _revPin(revPin)
        , _adcRef(4.3f)
        , _slope(0.025f)
        , _interceptDbm(-84.0f)
    {
    }

    /**
     * Initializes Nano Every internal ADC reference at its nominal 4.3 V.
     */
    inline bool begin()
    {
        return begin(INTERNAL4V3);
    }

    /**
     * Selects the internal ADC reference and sets the voltage used for conversion.
     * @param adcReference  INTERNAL0V55, INTERNAL1V1, INTERNAL1V5, INTERNAL2V5 or INTERNAL4V3
     * @param tuningRef   Tuning Vref in Volts; if omitted, the nominal value is used
     * @return false if adcReference is not supported
     */
    inline bool begin(uint8_t adcReference, float tuningRef = -1.0f)
    {
        float nominalRef;
        const __FlashStringHelper *refName;

        switch (adcReference) {
        case INTERNAL0V55: nominalRef = 0.55f; refName = F("INTERNAL0V55"); break;
        case INTERNAL1V1:  nominalRef = 1.1f;  refName = F("INTERNAL1V1");  break;
        case INTERNAL1V5:  nominalRef = 1.5f;  refName = F("INTERNAL1V5");  break;
        case INTERNAL2V5:  nominalRef = 2.5f;  refName = F("INTERNAL2V5");  break;
        case INTERNAL4V3:  nominalRef = 4.3f;  refName = F("INTERNAL4V3");  break;
        default: return false; // Reject it; don't let the core silently choose 0.55 V.
        }

        analogReference(adcReference);
        _adcRef = (tuningRef > 0.0f) ? tuningRef : nominalRef;
        Serial.print(F("begin(): ADC Internal Reference set to "));
        Serial.println(refName);
        Serial.print(F("\tVref for custom tuning calcs: ")); // used to tune the ADC conversion if needed.
        Serial.println(_adcRef);
        return true;
    }

#else
#warning "AD8307SWRMeter: Architecture not explicitly defined; defaulting to 10-bit analogRead."
    AD8307SWRMeter(uint8_t fwdPin, uint8_t revPin, int samples = 160, float adcRef = 5.0f)
        : _fwdPin(fwdPin)
        , _revPin(revPin)
        , _samples(samples)
        , _adcRef(adcRef)
        , _slope(0.025f)
        , _interceptDbm(-84.0f)
    {
    }

    inline void begin(float adcRef = -1.0f)
    {
        if (adcRef > 0.0f) {
            _adcRef = adcRef;
        }
    }
#endif

    /**
     * Sets custom slope (V/dB) and intercept (dBm) calibration constants.
     */
    inline void setCalibration(float slope, float interceptDbm)
    {
        _slope = slope;
        _interceptDbm = interceptDbm;
    }

    /**
     * Reads the ADC pins, converts to linear power, and calculates SWR & Return Loss.
     */
    inline Readings update()
    {
        Readings r;
        r.fwdVolts = readCalibratedVoltage(_fwdPin);
        r.revVolts = readCalibratedVoltage(_revPin);

        r.fwdPowerMW = voltageToLinearPower(r.fwdVolts);
        r.revPowerMW = voltageToLinearPower(r.revVolts);

        r.swr = calculateSWR(r.fwdPowerMW, r.revPowerMW);
        r.returnLossDB = calculateReturnLoss(r.fwdPowerMW, r.revPowerMW);
        return r;
    }

    inline float voltageToLinearPower(float vOut) const
    {
        if (vOut <= 0.05f) {
            return 0.0f; // Noise floor cutout (~0V)
        }

        // P(dBm) = (Vout / Slope) + Intercept
        float dBm = (vOut / _slope) + _interceptDbm;

        // P(mW) = 10^(dBm / 10)
        return powf(10.0f, dBm / 10.0f);
    }

    inline float calculateSWR(float fwdPower, float revPower) const
    {
        if (fwdPower <= 0.001f) {
            return 1.0f; // No detected forward power
        }

        if (revPower < 0.0f)
            revPower = 0.0f;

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
    inline float calculateReturnLoss(float fwdPower, float revPower) const
    {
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
    float _adcRef;
    float _slope;
    float _interceptDbm;

    inline float readCalibratedVoltage(uint8_t pin) const
    {
        // Read the specified ADC pin with calibration and averaging to reduce noise and account for ADC multiplexer switching effects.
        // When the MCU switches its internal ADC multiplexer from FWD (1.92 V) to REV (1.49 V) pin, the tiny internal
        // sample-and-hold capacitor still holds a bit of charge from the previous pin. With a 1 kΩ / 47 kΩ source impedance
        // on the board, that first read can pull the REV reading slightly up toward FWD (and pull FWD slightly down toward REV).
        // Tossing away the first read gives that capacitor time to fully charge/discharge to the new pin's true voltage before we
        // start accumulating.

        // By moving from 16 to 160 samples and adding a throwaway read, we should see two distinct improvements in FWD and
        // REV numbers:
        // Random Noise Drops in Half (√N Rule)
        //  Averaging random noise reduces it by the square root of the number of samples. Moving from 16 to 160 samples is
        //  a 10x increase, so your random noise spread drops by √10:
        //      sqrt(160/16) = sqrt(10) ≈ 3.16
        //
        // previous spread: ~18 mV (about ±9 mV)
        // Expected new spread: ~3–6 mV (roughly 1–1.5 LSBs at 4.3V reference)
        // Effect on Watts/SWR: calculated FWD power swing should tighten from ~2.9 W down to ~1.0–1.5 W, and SWR
        // reading should stay much steadier between prints.
        
        // Moving from 64 samples to 160 samples on the Arduino Nano Every (~104 µs per analogRead()) brings the averaging window 
        // right to 16.7 ms—which is exactly one full cycle of 60 Hz AC mains.
        // True 60 Hz & 120 Hz Hum Rejection (The Biggest Benefit) low pass filter effect is achieved by the boxcar averaging over one full AC cycle.
        // Because a boxcar average places deep filter notches at integer multiples of 1 / T_window:
        // First Notch: Drops from ~144 Hz down to ~60 Hz. Any 60 Hz mains hum riding on your bench power supply, ground loop, or 
        // coax shield gets integrated over one complete positive and negative half-cycle and cancels itself out.
        // Subsequent Notches: Fall directly at 120 Hz (full-wave rectified ripple), 180 Hz, and 240 Hz, effectively knocking 
        // out power-line harmonics simultaneously.
        //
        // 30-Dec-2026: ZV changed from fixed sample count to time-based averaging window for AC mains hum rejection.
        // to make the algorithm more robust against AC mains hum, we use a time-based averaging window that spans exactly one full cycle 
        // of the mains frequency.  This ensures that any 60 Hz hum (or its harmonics) present in the signal is effectively averaged 
        // out, leading to a more stable reading.

        analogRead(pin); // Dummy read to stabilize ADC before accumulation
        
#if defined(ARDUINO_ARCH_ESP32)
        uint32_t mvAccum = 0;
        for (int i = 0; i < _samples; i++) {
            mvAccum += analogReadMilliVolts(pin);
        }
        float avgMv = static_cast<float>(mvAccum) / static_cast<float>(_samples);
        return avgMv / 1000.0f; // Convert mV to Volts
#else
    // Use a time-based window to average analog readings over one full 60 Hz AC cycle for better hum rejection.
    // this provided a much more accurate method of averaging out the 60 Hz hum compared to a fixed sample count.
    // we are still getting about 137 samples. 
    // TODO?: measured analogRead() timing suggests 122 us per sample.  consider stopping the loop at 1/2 the 122us per sample to avoid overshooting the window.
    constexpr uint32_t SAMPLE_US = 122; // measured analogRead() timing in microseconds per sample
    constexpr uint32_t WINDOW_US = 16667-(SAMPLE_US/2);   // one 60 Hz cycle; use 20000 for 50 Hz

    uint32_t adcSum = 0;
    uint16_t count = 0;
    const uint32_t t0 = micros();
    while (micros() - t0 < WINDOW_US) {
        adcSum += analogRead(pin);
        count++;
    }
    float adcAvg = (count > 0) ? (static_cast<float>(adcSum) / count) : 0.0f;  // keep from division by zero
    
//  uint32_t elapsed = micros() - t0;
// Serial.print("Elapsed time: "); Serial.println(elapsed);  
// Serial.print(count); Serial.println(" samples"); // debug only
// Serial.print(elapsed/count); Serial.println(" us per sample"); // debug only

    return (adcAvg * _adcRef) / 1024.0f; // bother checking for / zero? cant really happen

#if 0 // older sample sample based method for averaging ADC readings, but depends on adc timing and may not effectively reject AC mains hum
uint32_t sum = 0;
uint32_t t0 = micros();


    uint32_t rawAccum = 0;
    for (int i = 0; i < _samples; i++) {
        rawAccum += analogRead(pin);
    }
    float avgRaw = static_cast<float>(rawAccum) / static_cast<float>(_samples);
uint32_t elapsed = micros() - t0; // Typical: ~17,800 to 19,000 us
Serial.print("Elapsed time: ");Serial.println(elapsed);
    return (avgRaw * _adcRef) / 1024.0f; // 10-bit ADC scaled by Vref
#endif

#endif
    }
};