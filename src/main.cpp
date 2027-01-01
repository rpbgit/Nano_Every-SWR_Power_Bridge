
/*
 AD8307 SWR and Power Bridge Example for ESP32 and Arduino Nano Every

Uses the DJOABR SWR and Power Bridge board, using the AD8307 IC for measuring forward and reflected power.

 https://projects.dj0abr.de/doku.php?id=en:pwrswr:pwrswr_overview

18-Dec-2026    v1.0    zv      Initial promotion to repository, added this version tracking header, dox directory references,
                                added calibration adjustment in setup() for the coupler's attenuation of ~49.72 dB. 
23-Dec-2026    v1.1    zv      Adjusted calibration based on FVP test jig results. Fitted from FVP test jig data for 50–500 W,
                                last calibration did not consider the voltage divider on the bridge which affects the slope
                                from the standard AD07 slope of 25 mV/dB new value is 20.3 mV/dB. 
29-Dec-2026    v1.2    zv      Change to using INTERNAL2V5 ADC reference for Arduino Nano Every and adjusted calibration accordingly. 
                                accomodate via changing header file to pass the reference voltage to the begin() method.
29-Dec-2026    v1.3    zv      Minor documentation updates and code cleanup, Vref is now set in begin() instead of the constructor
30-Dec-2026    v1.4    zv      added version tracking for the firmware header, updated FW_NAME to "AD8307 RF Coupler/Bridge", 
                                print FW version and build date/time in setup().  Begin() calc ref voltage now 2.5v (not 2.51).
                                since moving the NanoEvery, have not tested ESP32 version recently, may need further calibration/changes
30-Dec-2026    v1.5    zv      Implemented time-based averaging window for ADC readings to improve AC mains hum rejection.  No need for sample 
                                count parameter anymore.   should result in better rejection of AC mains hum since via the old method of fixed sample 
                                count, the averaging window was about 18.4ms (not 16.667) leading to incomplete cancellation.
01-Jan-2027    v1.6    zv      Adjusted measured Vref to 2.503 V based on FVP and Fluke measurements.
 
*/

#define FW_NAME     "AD8307 RF Coupler/Bridge"
#define FW_VERSION  "1.6"           // ALWAYS UPDATE WHEN CHANGING FIRMWARE !!!   DONT FORGET

#include "AD8307_SWR_Power_Bridge.h"
#include "stall.h"

#if defined(ARDUINO_ARCH_ESP32)
    constexpr uint8_t FWD_ADC_PIN = GPIO_NUM_13;
    constexpr uint8_t REV_ADC_PIN = GPIO_NUM_1;
    AD8307_SWR_Power_Bridge swrMeter(FWD_ADC_PIN, REV_ADC_PIN, 16);
#elif defined(ARDUINO_ARCH_MEGAAVR)
    constexpr uint8_t FWD_ADC_PIN = A0;
    constexpr uint8_t REV_ADC_PIN = A1;
    // The ADC reference (and measured Vref) is passed to begin() in setup().
    AD8307_SWR_Power_Bridge swrBridge(FWD_ADC_PIN, REV_ADC_PIN);
#endif

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.print(F(FW_NAME " v" FW_VERSION " built " __DATE__ " " __TIME__ "\n"));

    // Select the ADC reference and give its measured voltage (2.51 V initial, may have to tune).
    // the first parameter is the ADC reference set on the MCU, the second is an optional value
    // to be used for the actual calculations for tweaking the calibration if needed.
    if( false == swrBridge.begin(INTERNAL2V5, 2.503f)) {   // 1-Jan-2027  per FVP, measured Vref is 2.503 V with fluke is spot on
        Serial.println("Failed to initialize SWR Bridge! - Execution halted.");
        while(1); // halt execution
    }

    // Optional: Adjust default slope/intercept if calibrated on a test bench
    //swrBridge.setCalibration(0.025f, -84.0f);
    // zv - Adjusts for coupler attenuation
    //swrBridge.setCalibration(0.025f, -28.8f);  // adjusted fromobserved data from FVP test jig. 
    swrBridge.setCalibration(0.0203f, -45.75f);  // 23-Dec-2026 zv   Fitted from FVP test jig: 50–500 W
    
    Serial.println("AD8307 Coupler Initialized.");
}

void loop() {
    auto data = swrBridge.update();

#if defined(ARDUINO_ARCH_ESP32)
    Serial.printf("FWD: %.3f V (%6.2f mW) | REV: %.3f V (%6.2f mW) | SWR: %5.2f | RL: %5.2f dB\n",
                  data.fwdVolts, data.fwdPowerMW,
                  data.revVolts, data.revPowerMW,
                  data.swr, data.returnLossDB);
#else
    Serial.print("FWD: "); Serial.print(data.fwdVolts, 3);
    Serial.print(" V ("); Serial.print(data.fwdPowerMW/1000.0f, 2);
    Serial.print(" W) | REV: "); Serial.print(data.revVolts, 3);
    Serial.print(" V ("); Serial.print(data.revPowerMW/1000.0f, 2);
    Serial.print(" W) | SWR: "); Serial.print(data.swr, 2);
    Serial.print(" | RL: "); Serial.print(data.returnLossDB, 2);
    Serial.print(" dB " );
    // Delivered power == (forward - reflected) in Watts (heat losses not included )
    Serial.print(" | DLVD: "); Serial.print((data.fwdPowerMW/1000.0f)-((data.revPowerMW/1000.0f)), 2); Serial.print(" W");
    Serial.print("                   \n");
#endif
    delay(500);
stall();
}