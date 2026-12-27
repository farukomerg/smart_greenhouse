// ============================================================================
//  config.example.h - copy this file to config.h, then fill in your own values.
//  config.h is listed in .gitignore, so your password and token stay private.
// ============================================================================
#pragma once

// ---- 1. Wi-Fi (2.4 GHz only) and Blynk -------------------------------------
// Copy the three Blynk values from Blynk.Console > your device > Device Info.
#define WIFI_SSID           "YOUR_WIFI_NAME"
#define WIFI_PASS           "YOUR_WIFI_PASSWORD"
#define BLYNK_TEMPLATE_ID   "TMPLxxxxxxxx"
#define BLYNK_TEMPLATE_NAME "Smart Greenhouse"
#define BLYNK_AUTH_TOKEN    "YOUR_BLYNK_TOKEN"

// ---- 2. Demo mode ----------------------------------------------------------
// 1 = invented sensor values and 8 days of invented history, motors stay off.
//     Use it to try the AI and Blynk on a bare ESP32. Set to 0 for real use.
#define DEMO_MODE 0

// 1 = for a presentation: real sensors, fan and pump, but TinyCast starts at once
//     on 8 days of INVENTED history. Decides every 30 s instead of every 5 min.
//     Set to 0 for real use.
#define PRESENTATION_MODE 0

// ---- 3. Pins (your final wiring) -------------------------------------------
#define PIN_DHT    4
#define PIN_SDA    21
#define PIN_SCL    22
#define PIN_SOIL   34    // LM393 module AO
#define PIN_WATER  35    // HW-038 S
#define PIN_STBY   26    // TB6612 STBY, 10k to GND
#define PIN_FAN    27    // TB6612 AIN1 (AIN2 = GND, PWMA = 3.3V)
#define PIN_PUMP   25    // TB6612 BIN1 (BIN2 = GND, PWMB = 3.3V)

// ---- 4. Calibration: read the raw numbers with the HardwareTest sketch ------
#define SOIL_RAW_DRY   4095   // probe in dry soil
#define SOIL_RAW_WET   1400   // probe in soaked soil
#define WATER_RAW_LOW  0      // sensor just out of the water
#define WATER_RAW_FULL 1700   // tank full
#define ALTITUDE_M     0      // height above sea level, for the pressure reading

// ---- 5. Targets (can also be changed in Blynk) -----------------------------
#define DEFAULT_TEMP_TARGET 24.0f   // degC
#define DEFAULT_SOIL_TARGET 55.0f   // %

// ---- 6. Fan and pump -------------------------------------------------------
#define FAN_PWM_HZ     100    // 2-wire fans usually like slow PWM. Noisy? try 25000
#define FAN_MIN_PCT    40     // below this most small fans stall
#define PUMP_PWM_HZ    1000
#define PUMP_POWER_PCT 34     // % of the 5 V motor supply: 34 = about 1.7 V average

// ---- 7. Pump safety --------------------------------------------------------
#define WATER_MIN_PCT       15     // the pump never runs below this tank level
#define PUMP_SOAK_MIN       10     // pause after watering so the soil can react
#define PUMP_MAX_S_PER_DAY  90     // hard daily limit
#define PUMP_MAX_FAILS      3      // waterings without effect before locking

// ---- 8. Blynk traffic ------------------------------------------------------
// The free plan has a monthly message limit, so only changed values are sent.
#define BLYNK_PERIOD_S   360
#define LIVE_PERIOD_S    5         // while the "Live" switch is on (10 minutes)
#define BLYNK_HEARTBEAT  120
#define BLYNK_USE_SSL    0         // 1 = encrypted, but leaves too little RAM for TinyCast
