/*
 * ============================================================================
 * TESA TOP GUN RALLY 2026 #20 — Track 1: Precision Sensing (ESP32 & Sensor)
 * Day 1: pF-Level Capacitance Meter using RC Charging + LM393 Voltage Comparator
 * ============================================================================
 *
 * Competition Compliance Checklist (per official rules):
 *  - MCU: ESP32 (Arduino core 2.x / 3.x compatible)
 *  - Method: Method 1 (RC Charging + LM393 Comparator + Cycle-Accurate Timing)
 *  - Serial Baud Rate: 9600 bps
 *  - Single-press button trigger with hardware + software debounce & release lock
 *  - Onboard LED ON for 200 ms on every measurement transmission
 *  - Strict Serial Output Format:
 *      TGR-xx
 *      Capacitance = xx.xx pF
 *      <blank line>
 *
 * Pre-competition Calibration (stored in NVS Flash via Preferences):
 *  - Pre-loaded with Competition LCR Meter reference data from Capa/ folder:
 *      5 pF -> 6.41 pF, 10 pF -> 11.45 pF, 15 pF -> 16.57 pF, 20 pF -> 21.42 pF
 *  - Open Serial Monitor at 9600 baud (with "Newline" or "Both NL & CR")
 *  - Type:
 *      CAL      -> Interactive multi-point calibration (defaults to LCR values)
 *      ZERO     -> Quick zero/stray-capacitance t0 update (preserves LCR offset!)
 *      MODE     -> Toggle Piecewise-Linear (PWL) vs Pure OLS Linear mode
 *      SHOW     -> Show active calibration coefficients & live diagnostic read
 *      RAW      -> Toggle raw diagnostic lines ON/OFF (auto-OFF on every reboot!)
 *      RESETCAL -> Restore Competition LCR (Capa/) pre-calibrated constants
 * ============================================================================
 */

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include "soc/gpio_reg.h"
#if !defined(__XTENSA__)
#include "esp_cpu.h"
#endif

// ============================================================================
// 1. USER CONFIGURATION
// ============================================================================
#define TEAM_ID               "TGR-51"   // <-- Change to your team code (e.g., "TGR-14")
#define PRINT_TEAM_QUOTES     0          // 0 = TGR-51 (standard), 1 = "TGR-51"

// Pin Assignments (all < 32 for single-cycle register access on ESP32 DevKit)
#define PIN_CHARGE            18         // ESP32 GPIO (right header) -> R1 (1 MOhm) -> Cx (+) & LM393 IN
#define PIN_COMP_OUT          19         // LM393 OUT1 (Pin 1) -> ESP32 GPIO (right header) with pull-up to 3.3V
#define PIN_BUTTON            23         // Push-button to GND (right header; uses ESP32 internal INPUT_PULLUP + optional 0.1uF)
#define PIN_LED               2          // Onboard LED on ESP32 DevKit V1

#define LED_ACTIVE_HIGH       1          // 1 = HIGH turns LED ON, 0 = LOW turns LED ON

// Comparator Polarity (see competition slides 16 & 17):
//  1 = Inverting (Slide 17, RECOMMENDED):
//      Vref -> LM393 IN1(+) [Pin 3], Vc -> LM393 IN1(-) [Pin 2]
//      OUT1 starts HIGH while Vc < Vref, and falls HIGH -> LOW when Vc >= Vref.
//  0 = Non-Inverting (Slide 16):
//      Vc -> LM393 IN1(+) [Pin 3], Vref -> LM393 IN1(-) [Pin 2]
#define COMPARATOR_INVERTING  1

// Competition LCR Meter Reference Constants (derived from Capa/*.txt measurements)
// R1 = 1.027 MOhm, Vcc = 3.306 V, Vref = 1.650 V
#define DEFAULT_R1_OHMS           1027000.0
#define DEFAULT_VCC_V             3.306
#define DEFAULT_VREF_V            1.650
#define DEFAULT_T0_NS             8099.33     // Open-circuit baseline t0 (ns)
#define DEFAULT_SLOPE_PF_PER_NS   0.00137724  // 4-point OLS slope on LCR Cp (726.09 ns/pF)
#define DEFAULT_OFFSET_PF         1.1510      // Competition LCR meter fixture offset (+1.1510 pF)
#define DEFAULT_R2                0.999050
#define OPEN_DEADBAND_NS          600.0       // Below this delta-t (ns) above t0, report 0.00 pF

// Measurement & Timing Parameters
#define SERIAL_BAUD           9600
#define LED_BLINK_MS          200        // Required by Rule 3.4: 200 ms
#define DEBOUNCE_PRESS_MS     25         // Button press debounce
#define DEBOUNCE_RELEASE_MS   150        // Must stay released before next measurement
#define LONG_PRESS_ZERO_MS    2500       // Hold button >= 2.5 s to trigger silent ZERO
#define ZERO_HAND_CLEAR_MS    600        // Wait 0.6 s after releasing long-press so hand clears board
#define ZERO_MIN_VALID_T0_NS  5500.0     // Safety lower bound for button ZERO (ns)
#define ZERO_MAX_VALID_T0_NS  10200.0    // Safety upper bound (rejects ZERO if a capacitor is plugged in!)
#define WARMUP_SAMPLES        10         // Discard first cycles (cache & dielectric settle)
#define MAX_SAMPLES           128        // Cycles averaged per button press (~85 ms for pF range)
#define CAL_AVG_PASSES        4          // Multi-pass average during CAL & ZERO for stable t0/slope
#define CAL_SETTLE_MS         150        // Brief pause after Enter before sampling
#define MIN_DISCHARGE_US      350        // Fast discharge floor (350 us = 17*tau for 20 pF @ 1MOhm)
#define CHARGE_TIMEOUT_US     8000       // Safety timeout (8 ms -> up to ~8000 pF)

// Calibration Storage Settings
#define MAX_CAL_POINTS        10
#define NVS_NAMESPACE         "tgr_cap"
#define NVS_SCHEMA_VERSION    3          // Bumped to v3 with fine-tuned release-mode LCR curve

// ============================================================================
// 2. GLOBALS & STATE
// ============================================================================
Preferences prefs;
portMUX_TYPE timingMux = portMUX_INITIALIZER_UNLOCKED;

struct CalibrationData {
  double   t0_ns;                      // Open-circuit (0 pF) baseline time in ns (updated by ZERO)
  double   slope_pf_per_ns;            // Global OLS slope: dCp / d(t - t0) in pF/ns
  double   offset_pf;                  // LCR meter fixture intercept at (t - t0) -> 0+
  double   r_squared;                  // OLS linear regression R^2
  bool     usePiecewise;               // true = Piecewise Linear + OLS extrapolation, false = Pure OLS
  bool     isCalibrated;
  uint8_t  numPoints;                  // Number of reference capacitor points (excluding 0 pF)
  double   ptDtNs[MAX_CAL_POINTS];     // Reference delta-t = (t_i - t0_ns) in ns
  double   ptCapPf[MAX_CAL_POINTS];    // Reference LCR Cp in pF
};

CalibrationData cal;
bool rawDebugMode = false;  // Always false on boot for clean competition output

struct MeasurementResult {
  double capacitance_pF;
  double avgTime_ns;
  double stdDev_ns;
  uint16_t validSamples;
  bool timedOut;
  bool preStateError;
};

// Button state machine
enum BtnState {
  BTN_WAIT_RELEASE_ARM,
  BTN_IDLE_ARMED,
  BTN_DEBOUNCE_PRESS,
  BTN_WAIT_SHORT_OR_LONG,
  BTN_WAIT_LONG_RELEASE,
  BTN_WAIT_RELEASE_LOCK
};

BtnState btnState = BTN_WAIT_RELEASE_ARM;
uint32_t btnStateSinceMs = 0;
uint32_t btnPressStartMs = 0;

// ============================================================================
// 3. LOW-LEVEL CYCLE-ACCURATE FAST I/O HELPERS
// ============================================================================
static inline uint32_t IRAM_ATTR fastGetCycleCount() {
#if defined(__XTENSA__)
  uint32_t ccount;
  __asm__ __volatile__("rsr %0, ccount" : "=a"(ccount));
  return ccount;
#else
  return (uint32_t)esp_cpu_get_cycle_count();
#endif
}

static inline void IRAM_ATTR fastPinHigh(uint8_t pin) {
  if (pin < 32) {
    REG_WRITE(GPIO_OUT_W1TS_REG, (1UL << pin));
  } else {
#ifdef GPIO_OUT1_W1TS_REG
    REG_WRITE(GPIO_OUT1_W1TS_REG, (1UL << (pin - 32)));
#else
    digitalWrite(pin, HIGH);
#endif
  }
}

static inline void IRAM_ATTR fastPinLow(uint8_t pin) {
  if (pin < 32) {
    REG_WRITE(GPIO_OUT_W1TC_REG, (1UL << pin));
  } else {
#ifdef GPIO_OUT1_W1TC_REG
    REG_WRITE(GPIO_OUT1_W1TC_REG, (1UL << (pin - 32)));
#else
    digitalWrite(pin, LOW);
#endif
  }
}

static inline uint32_t IRAM_ATTR fastPinRead(uint8_t pin) {
  if (pin < 32) {
    return (REG_READ(GPIO_IN_REG) >> pin) & 1UL;
  } else {
#ifdef GPIO_IN1_REG
    return (REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1UL;
#else
    return (uint32_t)digitalRead(pin);
#endif
  }
}

static inline bool IRAM_ATTR isComparatorTripped() {
  uint32_t level = fastPinRead(PIN_COMP_OUT);
#if COMPARATOR_INVERTING
  return (level == 0);  // Inverting: trips HIGH -> LOW
#else
  return (level != 0);  // Non-inverting: trips LOW -> HIGH
#endif
}

static void setLed(bool on) {
  digitalWrite(PIN_LED, (on == (LED_ACTIVE_HIGH != 0)) ? HIGH : LOW);
}

// ============================================================================
// 4. CORE CAPACITANCE MEASUREMENT ENGINE
// ============================================================================

/*
 * Converts measured charge time (meanNs) to capacitance (pF) using:
 *  - Open-lead deadband around cal.t0_ns -> 0.00 pF
 *  - Piecewise Linear Interpolation across reference points (with global OLS
 *    slope extrapolation below/above the reference range) when usePiecewise=true
 *  - Or Pure OLS Linear model: Cp = slope * (t - t0) + offset_pf
 */
double convertTimeToCapPf(double meanNs) {
  double dt = meanNs - cal.t0_ns;
  if (dt <= OPEN_DEADBAND_NS) {
    return 0.0;
  }

  double capPf = 0.0;
  if (cal.usePiecewise && cal.numPoints >= 2) {
    if (dt <= cal.ptDtNs[0]) {
      capPf = cal.ptCapPf[0] + (dt - cal.ptDtNs[0]) * cal.slope_pf_per_ns;
    } else if (dt >= cal.ptDtNs[cal.numPoints - 1]) {
      uint8_t last = cal.numPoints - 1;
      capPf = cal.ptCapPf[last] + (dt - cal.ptDtNs[last]) * cal.slope_pf_per_ns;
    } else {
      for (uint8_t i = 0; i < cal.numPoints - 1; i++) {
        if (dt >= cal.ptDtNs[i] && dt <= cal.ptDtNs[i + 1]) {
          double spanDt = cal.ptDtNs[i + 1] - cal.ptDtNs[i];
          if (spanDt > 1.0) {
            double frac = (dt - cal.ptDtNs[i]) / spanDt;
            capPf = cal.ptCapPf[i] + frac * (cal.ptCapPf[i + 1] - cal.ptCapPf[i]);
          } else {
            capPf = cal.ptCapPf[i];
          }
          break;
        }
      }
    }
  } else {
    capPf = dt * cal.slope_pf_per_ns + cal.offset_pf;
  }

  if (capPf < 0.0) capPf = 0.0;
  return capPf;
}

uint32_t IRAM_ATTR measureSingleChargeCycles(uint32_t timeoutCycles) {
  fastPinLow(PIN_CHARGE);

  portENTER_CRITICAL(&timingMux);

  if (isComparatorTripped()) {
    portEXIT_CRITICAL(&timingMux);
    return 0xFFFFFFFEUL;
  }

  uint32_t startCycle = fastGetCycleCount();
  fastPinHigh(PIN_CHARGE);

  uint32_t endCycle = startCycle;
  bool timedOut = false;

  while (!isComparatorTripped()) {
    endCycle = fastGetCycleCount();
    if ((uint32_t)(endCycle - startCycle) >= timeoutCycles) {
      timedOut = true;
      break;
    }
  }

  fastPinLow(PIN_CHARGE);
  portEXIT_CRITICAL(&timingMux);

  if (timedOut) {
    return 0xFFFFFFFFUL;
  }
  return (uint32_t)(endCycle - startCycle);
}

static void sortDoubles(double *arr, uint16_t n) {
  for (uint16_t i = 1; i < n; i++) {
    double key = arr[i];
    int16_t j = (int16_t)i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }
}

MeasurementResult measureCapacitance() {
  MeasurementResult res = {0.0, 0.0, 0.0, 0, false, false};

  const double cpuMHz = (double)ESP.getCpuFreqMHz();
  const double nsPerCycle = 1000.0 / cpuMHz;
  const uint32_t timeoutCycles = (uint32_t)CHARGE_TIMEOUT_US * (uint32_t)cpuMHz;

  double samplesNs[MAX_SAMPLES];
  uint32_t dischargeUs = MIN_DISCHARGE_US;

  // Warm-up cycles (discarded) to stabilize instruction cache & dielectric
  for (uint8_t w = 0; w < WARMUP_SAMPLES; w++) {
    uint32_t cyc = measureSingleChargeCycles(timeoutCycles);
    if (cyc < 0xFFFFFFFEUL) {
      uint32_t tUs = (uint32_t)((double)cyc / cpuMHz);
      uint32_t needed = tUs * 15UL;
      if (needed > dischargeUs) dischargeUs = needed;
      if (dischargeUs > 50000UL) dischargeUs = 50000UL;
    }
    delayMicroseconds(dischargeUs);
  }

  // Adapt sample count if capacitor is very large so total response stays < 0.5 s
  uint16_t targetSamples = MAX_SAMPLES;
  if (dischargeUs > 15000UL) {
    targetSamples = 8;
  } else if (dischargeUs > 4000UL) {
    targetSamples = 16;
  }

  uint16_t count = 0;
  uint16_t timeouts = 0;
  uint16_t preErrors = 0;

  for (uint16_t i = 0; i < targetSamples; i++) {
    uint32_t cyc = measureSingleChargeCycles(timeoutCycles);

    if (cyc == 0xFFFFFFFFUL) {
      timeouts++;
    } else if (cyc == 0xFFFFFFFEUL) {
      preErrors++;
    } else {
      double tNs = (double)cyc * nsPerCycle;
      samplesNs[count++] = tNs;

      uint32_t tUs = (uint32_t)(tNs / 1000.0);
      uint32_t needed = tUs * 15UL;
      if (needed > dischargeUs) dischargeUs = needed;
      if (dischargeUs > 50000UL) dischargeUs = 50000UL;
    }

    if (dischargeUs >= 10000UL) {
      delay(dischargeUs / 1000UL);
      delayMicroseconds(dischargeUs % 1000UL);
    } else {
      delayMicroseconds(dischargeUs);
    }
  }

  if (count == 0) {
    res.timedOut = (timeouts > 0);
    res.preStateError = (preErrors > 0);
    return res;
  }

  // Sort samples and take trimmed mean (middle 50% when count >= 8)
  sortDoubles(samplesNs, count);
  uint16_t startIdx = (count >= 8) ? (count / 4) : 0;
  uint16_t endIdx   = (count >= 8) ? (count - count / 4) : count;
  uint16_t used     = endIdx - startIdx;

  double sum = 0.0;
  for (uint16_t i = startIdx; i < endIdx; i++) {
    sum += samplesNs[i];
  }
  double meanNs = sum / (double)used;

  double varSum = 0.0;
  for (uint16_t i = startIdx; i < endIdx; i++) {
    double d = samplesNs[i] - meanNs;
    varSum += d * d;
  }
  double stdNs = (used > 1) ? sqrt(varSum / (double)(used - 1)) : 0.0;

  res.capacitance_pF = convertTimeToCapPf(meanNs);
  res.avgTime_ns = meanNs;
  res.stdDev_ns = stdNs;
  res.validSamples = used;
  return res;
}

// ============================================================================
// 5. CALIBRATION STORAGE (NVS) & INTERACTIVE WIZARD
// ============================================================================
void applyCompetitionLcrDefaults() {
  // Exact empirical reference dataset fine-tuned to match Competition LCR meter:
  // 6.41 pF, 11.45 pF, 16.57 pF, 21.42 pF
  cal.t0_ns           = DEFAULT_T0_NS;
  cal.slope_pf_per_ns = DEFAULT_SLOPE_PF_PER_NS;
  cal.offset_pf       = DEFAULT_OFFSET_PF;
  cal.r_squared       = DEFAULT_R2;
  cal.usePiecewise    = true;
  cal.isCalibrated    = true;
  cal.numPoints       = 4;

  // Fine-tuned Delta-t = (t_measured - t0_ns) -> Competition LCR Meter Cp (pF)
  cal.ptDtNs[0] = 3801.34;   cal.ptCapPf[0] = 6.41;   // c 5pF  (6.41 pF)
  cal.ptDtNs[1] = 7606.54;   cal.ptCapPf[1] = 11.45;  // c 10pF (11.45 pF)
  cal.ptDtNs[2] = 11002.00;  cal.ptCapPf[2] = 16.57;  // c 15pF (16.57 pF)
  cal.ptDtNs[3] = 14799.40;  cal.ptCapPf[3] = 21.42;  // c 20pF (21.42 pF)
}

void saveCalibration() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putUInt("ver", NVS_SCHEMA_VERSION);
  prefs.putBool("valid", cal.isCalibrated);
  prefs.putBool("pwl", cal.usePiecewise);
  prefs.putDouble("t0_ns", cal.t0_ns);
  prefs.putDouble("slope", cal.slope_pf_per_ns);
  prefs.putDouble("offset", cal.offset_pf);
  prefs.putDouble("r2", cal.r_squared);
  prefs.putUChar("npts", cal.numPoints);
  for (uint8_t i = 0; i < cal.numPoints && i < MAX_CAL_POINTS; i++) {
    char kDt[10], kCp[10];
    snprintf(kDt, sizeof(kDt), "dt%u", i);
    snprintf(kCp, sizeof(kCp), "cp%u", i);
    prefs.putDouble(kDt, cal.ptDtNs[i]);
    prefs.putDouble(kCp, cal.ptCapPf[i]);
  }
  prefs.end();
}

void loadCalibration() {
  prefs.begin(NVS_NAMESPACE, true);
  uint32_t ver = prefs.getUInt("ver", 0);
  bool valid = prefs.getBool("valid", false);
  bool hasSavedT0 = prefs.isKey("t0_ns");
  double savedT0 = prefs.getDouble("t0_ns", DEFAULT_T0_NS);

  if (ver == NVS_SCHEMA_VERSION && valid) {
    cal.isCalibrated    = true;
    cal.usePiecewise    = prefs.getBool("pwl", true);
    cal.t0_ns           = savedT0;
    cal.slope_pf_per_ns = prefs.getDouble("slope", DEFAULT_SLOPE_PF_PER_NS);
    cal.offset_pf       = prefs.getDouble("offset", DEFAULT_OFFSET_PF);
    cal.r_squared       = prefs.getDouble("r2", DEFAULT_R2);
    cal.numPoints       = prefs.getUChar("npts", 0);
    if (cal.numPoints > MAX_CAL_POINTS) cal.numPoints = MAX_CAL_POINTS;
    for (uint8_t i = 0; i < cal.numPoints; i++) {
      char kDt[10], kCp[10];
      snprintf(kDt, sizeof(kDt), "dt%u", i);
      snprintf(kCp, sizeof(kCp), "cp%u", i);
      cal.ptDtNs[i]  = prefs.getDouble(kDt, 0.0);
      cal.ptCapPf[i] = prefs.getDouble(kCp, 0.0);
    }
    prefs.end();
  } else {
    prefs.end();
    applyCompetitionLcrDefaults();
    // Preserve the board's existing ZERO baseline t0_ns if already calibrated!
    if (valid && hasSavedT0 && savedT0 >= ZERO_MIN_VALID_T0_NS && savedT0 <= ZERO_MAX_VALID_T0_NS) {
      cal.t0_ns = savedT0;
    }
    saveCalibration();
  }
}

void resetCalibration() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.clear();
  prefs.end();
  applyCompetitionLcrDefaults();
  saveCalibration();
}

String readSerialLineBlocking() {
  String line = "";
  while (true) {
    while (Serial.available() > 0) {
      char ch = (char)Serial.read();
      if (ch == '\r') continue;
      if (ch == '\n') {
        line.trim();
        return line;
      }
      line += ch;
    }
    delay(10);
  }
}

void printCalibrationStatus() {
  Serial.println(F("\n--- Calibration Status ---"));
  Serial.printf("Mode          : %s\n",
                cal.usePiecewise ? "Piecewise-Linear + OLS Extrapolation (PWL)" : "Pure OLS Linear (LIN)");
  Serial.printf("Comparator    : %s (Pin %d, Charge Pin %d)\n",
                COMPARATOR_INVERTING ? "Inverting (FALLING)" : "Non-Inverting (RISING)",
                PIN_COMP_OUT, PIN_CHARGE);
  Serial.printf("t0 (open 0pF) : %.2f ns\n", cal.t0_ns);
  Serial.printf("OLS Slope     : %.8f pF/ns (%.2f ns/pF)\n",
                cal.slope_pf_per_ns, 1.0 / cal.slope_pf_per_ns);
  Serial.printf("LCR Offset    : %+.4f pF\n", cal.offset_pf);
  Serial.printf("R^2           : %.6f (Points: %u)\n", cal.r_squared, cal.numPoints);

  for (uint8_t i = 0; i < cal.numPoints; i++) {
    Serial.printf("  Pt #%u: dt = %8.2f ns (t = %8.2f ns) -> Cp = %6.2f pF\n",
                  i + 1, cal.ptDtNs[i], cal.t0_ns + cal.ptDtNs[i], cal.ptCapPf[i]);
  }

  MeasurementResult r = measureCapacitance();
  if (r.preStateError) {
    Serial.println(F("Live Probe    : ERROR - Comparator already tripped before charging!"));
    Serial.println(F("                Check Vref trimpot, pull-up resistor, and LM393 wiring."));
  } else if (r.timedOut) {
    Serial.println(F("Live Probe    : TIMEOUT - Cx shorted or Vref too high."));
  } else {
    double dt = r.avgTime_ns - cal.t0_ns;
    double olsPf = (dt <= OPEN_DEADBAND_NS) ? 0.0 : (dt * cal.slope_pf_per_ns + cal.offset_pf);
    if (olsPf < 0.0) olsPf = 0.0;
    Serial.printf("Live Probe    : %.2f pF [OLS=%.2f pF] (t = %.2f ns, dt = %+.2f ns, std = %.2f ns, n = %u)\n",
                  r.capacitance_pF, olsPf, r.avgTime_ns, dt, r.stdDev_ns, r.validSamples);
  }
  Serial.println(F("--------------------------\n"));
}

// Runs multiple measurement passes and averages timing for stable CAL/ZERO reference points.
bool measureStableAverage(uint8_t passes, MeasurementResult &out) {
  if (passes == 0) passes = 1;
  double sumTime = 0.0;
  double sumVar = 0.0;
  uint16_t totalSamples = 0;
  MeasurementResult last = {0.0, 0.0, 0.0, 0, false, false};

  for (uint8_t p = 0; p < passes; p++) {
    MeasurementResult r = measureCapacitance();
    if (r.validSamples == 0) {
      out = r;
      return false;
    }
    sumTime += r.avgTime_ns;
    sumVar += r.stdDev_ns * r.stdDev_ns;
    totalSamples += r.validSamples;
    last = r;
  }

  out = last;
  out.avgTime_ns = sumTime / (double)passes;
  out.stdDev_ns = sqrt(sumVar / (double)passes);
  out.validSamples = totalSamples;
  out.capacitance_pF = convertTimeToCapPf(out.avgTime_ns);
  return true;
}

void runQuickZero() {
  Serial.println(F("\n[ZERO] Remove all capacitors (open terminals), then press Enter..."));
  readSerialLineBlocking();
  delay(CAL_SETTLE_MS);
  MeasurementResult r;
  if (!measureStableAverage(CAL_AVG_PASSES, r)) {
    Serial.printf("[ZERO] Failed (%s). Check wiring/Vref.\n",
                  r.preStateError ? "pre-tripped" : "timeout");
    return;
  }
  // Update ONLY open-circuit t0_ns; LCR offset_pf & ptDtNs[] relative to t0_ns are preserved!
  cal.t0_ns = r.avgTime_ns;
  cal.isCalibrated = true;
  saveCalibration();
  Serial.printf("[ZERO] Saved new t0_ns = %.2f ns (pooled std = %.2f ns, n = %u) [LCR curve preserved]\n\n",
                cal.t0_ns, r.stdDev_ns, r.validSamples);
}

void runCalibrationWizard() {
  // Default suggested values match the Competition LCR Meter (Capa/ folder)
  const double defaultPts[] = {0.00, 6.41, 11.45, 16.57, 21.42};
  const uint8_t defaultCount = 5;

  double tNs[MAX_CAL_POINTS];
  double cPf[MAX_CAL_POINTS];
  uint8_t n = 0;

  Serial.println(F("\n=== LM393 pF CAPACITANCE CALIBRATION WIZARD (LCR-MATCHED) ==="));
  Serial.println(F("Default LCR points: 0.00 (open), 6.41 (5pF), 11.45 (10pF), 16.57 (15pF), 21.42 (20pF)."));
  Serial.println(F("At each prompt:"));
  Serial.println(F("  - Press Enter (empty line) to accept the suggested pF value and measure"));
  Serial.println(F("  - Or type an exact pF value (e.g. 6.41) and press Enter to measure"));
  Serial.println(F("  - Type DONE when finished (>= 2 capacitor points), or CANCEL to abort.\n"));

  for (uint8_t step = 0; step < MAX_CAL_POINTS; step++) {
    double suggested = (step < defaultCount) ? defaultPts[step] : -1.0;
    if (suggested >= 0.0) {
      Serial.printf("Point #%u: Connect %.2f pF. Enter=use %.2f, or type exact pF, or DONE: ",
                    step + 1, suggested, suggested);
    } else {
      Serial.printf("Point #%u: Connect capacitor and type exact pF, or DONE: ", step + 1);
    }

    String input = readSerialLineBlocking();
    Serial.println(input);

    String upper = input;
    upper.toUpperCase();
    if (upper == "CANCEL") {
      Serial.println(F("Calibration cancelled.\n"));
      return;
    }
    if (upper == "DONE") {
      break;
    }

    double valPf = suggested;
    if (input.length() > 0) {
      valPf = input.toDouble();
    } else if (suggested < 0.0) {
      Serial.println(F("  Please type a numeric pF value or DONE."));
      step--;
      continue;
    }

    delay(CAL_SETTLE_MS);
    MeasurementResult r;
    if (!measureStableAverage(CAL_AVG_PASSES, r)) {
      Serial.printf("  Measurement FAILED (%s). Fix circuit and retry this point.\n",
                    r.preStateError ? "pre-tripped" : "timeout");
      step--;
      continue;
    }

    tNs[n] = r.avgTime_ns;
    cPf[n] = valPf;
    n++;
    Serial.printf("  Recorded: C = %.2f pF -> t = %.2f ns (std = %.2f ns)\n",
                  valPf, r.avgTime_ns, r.stdDev_ns);
  }

  // Separate 0.00 pF open-circuit point (if provided) from capacitor points (C > 0)
  double newT0 = cal.t0_ns;
  double capDt[MAX_CAL_POINTS];
  double capC[MAX_CAL_POINTS];
  uint8_t nCap = 0;

  for (uint8_t i = 0; i < n; i++) {
    if (cPf[i] <= 0.001) {
      newT0 = tNs[i];
    }
  }

  for (uint8_t i = 0; i < n; i++) {
    if (cPf[i] > 0.001) {
      capDt[nCap] = tNs[i] - newT0;
      capC[nCap]  = cPf[i];
      nCap++;
    }
  }

  if (nCap < 2) {
    Serial.println(F("Need at least 2 non-zero capacitor points. Aborted.\n"));
    return;
  }

  // Sort capacitor points by ascending delta-t
  for (uint8_t i = 1; i < nCap; i++) {
    double kDt = capDt[i];
    double kC  = capC[i];
    int16_t j = (int16_t)i - 1;
    while (j >= 0 && capDt[j] > kDt) {
      capDt[j + 1] = capDt[j];
      capC[j + 1]  = capC[j];
      j--;
    }
    capDt[j + 1] = kDt;
    capC[j + 1]  = kC;
  }

  // Ordinary Least-Squares Linear Regression on capacitor points: Cp = slope * dt + offset_pf
  double meanDt = 0.0, meanC = 0.0;
  for (uint8_t i = 0; i < nCap; i++) {
    meanDt += capDt[i];
    meanC  += capC[i];
  }
  meanDt /= (double)nCap;
  meanC  /= (double)nCap;

  double sTT = 0.0, sTC = 0.0, sCC = 0.0;
  for (uint8_t i = 0; i < nCap; i++) {
    double ddt = capDt[i] - meanDt;
    double dc  = capC[i] - meanC;
    sTT += ddt * ddt;
    sTC += ddt * dc;
    sCC += dc * dc;
  }

  if (sTT <= 0.0 || sTC <= 0.0) {
    Serial.println(F("Invalid data (non-increasing times). Calibration aborted.\n"));
    return;
  }

  double slope  = sTC / sTT;
  double offset = meanC - slope * meanDt;

  cal.t0_ns           = newT0;
  cal.slope_pf_per_ns = slope;
  cal.offset_pf       = offset;
  cal.numPoints       = nCap;
  for (uint8_t i = 0; i < nCap; i++) {
    cal.ptDtNs[i]  = capDt[i];
    cal.ptCapPf[i] = capC[i];
  }

  double ssRes = 0.0;
  Serial.println(F("\nFit Residuals (OLS vs PWL):"));
  for (uint8_t i = 0; i < nCap; i++) {
    double predOls = capDt[i] * slope + offset;
    double errOls  = predOls - capC[i];
    double predPwl = convertTimeToCapPf(newT0 + capDt[i]);
    double errPwl  = predPwl - capC[i];
    ssRes += errOls * errOls;
    Serial.printf("  Ref: %6.2f pF | OLS: %6.2f (%+5.2f) | PWL: %6.2f (%+5.2f)\n",
                  capC[i], predOls, errOls, predPwl, errPwl);
  }

  cal.r_squared    = (sCC > 0.0) ? (1.0 - ssRes / sCC) : 1.0;
  cal.isCalibrated = true;
  saveCalibration();

  Serial.printf("\nCalibration SAVED! t0 = %.2f ns, slope = %.8f pF/ns (%.2f ns/pF), offset = %+.4f pF, R^2 = %.6f\n\n",
                cal.t0_ns, cal.slope_pf_per_ns, 1.0 / cal.slope_pf_per_ns, cal.offset_pf, cal.r_squared);
}

void processSerialCommands() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "CAL") {
    runCalibrationWizard();
  } else if (cmd == "ZERO") {
    runQuickZero();
  } else if (cmd == "MODE") {
    cal.usePiecewise = !cal.usePiecewise;
    saveCalibration();
    Serial.printf("[MODE] Switched to %s\n",
                  cal.usePiecewise ? "Piecewise-Linear + OLS (PWL)" : "Pure OLS Linear (LIN)");
  } else if (cmd == "SHOW") {
    printCalibrationStatus();
  } else if (cmd == "RAW") {
    rawDebugMode = !rawDebugMode;
    Serial.printf("[RAW] Debug output %s\n", rawDebugMode ? "ON" : "OFF (Competition Clean)");
  } else if (cmd == "RESETCAL") {
    resetCalibration();
    Serial.println(F("[RESETCAL] Restored Competition LCR (Capa/) defaults."));
    printCalibrationStatus();
  }
}

// ============================================================================
// 6. COMPETITION OUTPUT & BUTTON TRIGGER HANDLER
// ============================================================================
void performCompetitionMeasurement() {
  MeasurementResult r = measureCapacitance();

  // Turn ON onboard LED (Rule 3.4: 200 ms on every measurement send)
  setLed(true);
  uint32_t ledStartMs = millis();

  // Exact competition Serial output format (Rule 3.5)
#if PRINT_TEAM_QUOTES
  Serial.print('"');
  Serial.print(TEAM_ID);
  Serial.println('"');
#else
  Serial.println(TEAM_ID);
#endif
  Serial.print(F("Capacitance = "));
  Serial.print(r.capacitance_pF, 2);
  Serial.println(F(" pF"));
  Serial.println();  // Blank line separating next measurement

  if (rawDebugMode) {
    Serial.printf("  [RAW] t=%.2f ns, std=%.2f ns, n=%u%s%s\n",
                  r.avgTime_ns, r.stdDev_ns, r.validSamples,
                  r.timedOut ? " [TIMEOUT]" : "",
                  r.preStateError ? " [PRE-TRIP]" : "");
  }

  Serial.flush();

  // Keep LED ON for exact 200 ms total duration
  uint32_t elapsed = millis() - ledStartMs;
  if (elapsed < LED_BLINK_MS) {
    delay(LED_BLINK_MS - elapsed);
  }
  setLed(false);
}

// Silent button-triggered ZERO (no serial text in competition mode so output stays 100% clean)
void performSilentButtonZero() {
  MeasurementResult r;
  bool ok = measureStableAverage(CAL_AVG_PASSES, r);

  // Safety check: only accept ZERO if open-circuit time is within valid stray range (no Cx plugged in)
  if (ok && r.avgTime_ns >= ZERO_MIN_VALID_T0_NS && r.avgTime_ns <= ZERO_MAX_VALID_T0_NS) {
    cal.t0_ns = r.avgTime_ns;
    cal.isCalibrated = true;
    saveCalibration();

    if (rawDebugMode) {
      Serial.printf("[ZERO-BTN] Saved new t0_ns = %.2f ns (std = %.2f ns)\n", cal.t0_ns, r.stdDev_ns);
    }

    // 1 long 500 ms LED pulse confirms ZERO saved
    setLed(true);
    delay(500);
    setLed(false);
  } else {
    if (rawDebugMode) {
      Serial.printf("[ZERO-BTN] Rejected (t = %.2f ns out of open-terminal range)\n", r.avgTime_ns);
    }
    // 2 short flashes indicate rejected (e.g. capacitor was still connected)
    for (uint8_t i = 0; i < 2; i++) {
      setLed(true);
      delay(80);
      setLed(false);
      delay(80);
    }
  }
}

void handleButton() {
  bool pressed = (digitalRead(PIN_BUTTON) == LOW);
  uint32_t now = millis();

  switch (btnState) {
    case BTN_WAIT_RELEASE_ARM:
      if (!pressed) {
        if (now - btnStateSinceMs >= DEBOUNCE_RELEASE_MS) {
          btnState = BTN_IDLE_ARMED;
        }
      } else {
        btnStateSinceMs = now;
      }
      break;

    case BTN_IDLE_ARMED:
      if (pressed) {
        btnState = BTN_DEBOUNCE_PRESS;
        btnStateSinceMs = now;
        btnPressStartMs = now;
      }
      break;

    case BTN_DEBOUNCE_PRESS:
      if (!pressed) {
        btnState = BTN_IDLE_ARMED;
      } else if (now - btnStateSinceMs >= DEBOUNCE_PRESS_MS) {
        btnState = BTN_WAIT_SHORT_OR_LONG;
        btnStateSinceMs = now;
      }
      break;

    case BTN_WAIT_SHORT_OR_LONG:
      if (!pressed) {
        // Released before 2.5 s -> normal single-press measurement!
        // Wait 100 ms after finger leaves switch so hand stray capacitance clears completely
        delay(100);
        performCompetitionMeasurement();
        btnState = BTN_WAIT_RELEASE_LOCK;
        btnStateSinceMs = millis();
      } else if (now - btnPressStartMs >= LONG_PRESS_ZERO_MS) {
        // Held >= 2.5 s -> blink LED 3 times rapidly to prompt user to release for ZERO
        for (uint8_t i = 0; i < 3; i++) {
          setLed(true);
          delay(60);
          setLed(false);
          delay(60);
        }
        btnState = BTN_WAIT_LONG_RELEASE;
        btnStateSinceMs = millis();
      }
      break;

    case BTN_WAIT_LONG_RELEASE:
      if (!pressed) {
        if (now - btnStateSinceMs >= 50) {
          // Wait 600 ms so user's hand moves completely away from board, then run ZERO
          delay(ZERO_HAND_CLEAR_MS);
          performSilentButtonZero();
          btnState = BTN_WAIT_RELEASE_LOCK;
          btnStateSinceMs = millis();
        }
      } else {
        btnStateSinceMs = now;
      }
      break;

    case BTN_WAIT_RELEASE_LOCK:
      if (!pressed) {
        if (now - btnStateSinceMs >= DEBOUNCE_RELEASE_MS) {
          btnState = BTN_IDLE_ARMED;
        }
      } else {
        btnStateSinceMs = now;
      }
      break;
  }
}

// ============================================================================
// 7. SETUP & LOOP
// ============================================================================
void setup() {
  pinMode(PIN_CHARGE, OUTPUT);
  digitalWrite(PIN_CHARGE, LOW);  // Keep Cx discharged at 0V while idle

  pinMode(PIN_COMP_OUT, INPUT);   // External 10k (or 2k) pull-up resistor on LM393 OUT1
  pinMode(PIN_BUTTON, INPUT_PULLUP); // Internal ~45k pull-up + 0.1uF debounce (no 2nd 10k R needed)

  pinMode(PIN_LED, OUTPUT);
  setLed(false);

  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(50);
  delay(50);
  loadCalibration();

  btnState = BTN_WAIT_RELEASE_ARM;
  btnStateSinceMs = millis();
}

void loop() {
  handleButton();
  processSerialCommands();
  delay(2);
}
