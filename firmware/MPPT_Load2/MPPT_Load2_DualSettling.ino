// MPPT_Load2_DualSettling.ino
// Load 1 MPPT + Load 2 5 V buck, together, on one Arduino Mega 2560.
//
// Load 1: coarse-to-fine three-point P&O MPPT (converted from the MATLAB function
//         MPPT(Vpv, Ipv)). Sample time 0.1 s.
// Load 2: 5 V buck with PI control (gains L2_KP / L2_KI below, 500 Hz loop, 0.8 s soft start).
//
// Logging: millis() since Arduino boot; every 20 ms with Load 1 OFF,
// every 100 ms with MPPT enabled. Both loads start OFF; serial commands control them.
//   ts2_ms   Load 2 settling: ms since start when Vout2 last entered the +/-2 % band, -1 = outside
//   rip2_mV  Load 2 ripple estimate (p-p of a burst of raw ADC samples)
//   rip1_V / ripPV_V / ripI_mA  p-p of raw samples of Load 1 Vout / panel voltage / panel current
//   pk1_V / pk2_V               highest Load 1 / Load 2 output voltage since start
// All ripple numbers are ADC estimates (aliased, ~10 kHz sampling, current sensor has a 1.6 kHz
// RC filter): use a scope for the real switching ripple.
//
// Pins:  A0 = PV voltage divider (47k/10k)     A1 = LM324 current sense
//        A2 = Load 1 output voltage divider (47k/10k)
//        A3 = Load 2 output divider (100k/100k)
//        D9 = M1 gate drive (held ON)           D10 = M2 PWM (Timer2, OC2A)
//        D8 = Load 2 buck gate drive (Timer4, OC4C, 2 kHz)
//
// States: 0 = Centre, 1 = Higher duty, 2 = Lower duty / compare,
//         3 = Climb,  4 = Hold
// Phase:  0 = fast coarse search, 1 = accurate fine search

#include <math.h>

// ---------------- Pins ----------------
const int PV_V_PIN  = A0;
const int PV_I_PIN  = A1;
const int OUT_V_PIN = A2;
const int M1_PIN    = 9;
const int M2_PIN    = 10;

// ---------------- Sensor constants ----------------
const float DIVIDER_RATIO = 57.0f / 10.0f;
const float VOLTAGE_CAL   = 1.01787f;
const float K  = 8.0f;      // V/A   (current sensor slope, calibrated against a meter)
const float V0 = 0.078f;    // V     (A1 at zero current, supply on)

// ---------------- Control timing / protection ----------------
const unsigned long TS_MS = 100;   // MPPT sample time (0.1 s)
const unsigned long LOG_FAST_MS = 20;   // log interval during the start-up wait
const float VOUT_MAX = 20.5f;      // software output limit (delete if not wanted)

// ---------------- PWM on D10 (Timer2, fast PWM, 8-bit) ----------------
// Prescaler bits for TCCR2B (CS22:CS20) and resulting PWM frequency:
//   0x01 = /1    62.5 kHz      0x02 = /8    7.81 kHz
//   0x03 = /32   1.95 kHz      0x04 = /64   976 Hz
//   0x05 = /128  488 Hz        0x06 = /256  244 Hz   0x07 = /1024  61 Hz
// 7.8 kHz is used here: at ~1 kHz the switching ripple made the current sensor over-read.
const uint8_t PWM_PRESCALER_BITS = 0x02;

void setupPWM() {
  pinMode(M2_PIN, OUTPUT);
  digitalWrite(M2_PIN, LOW);
  TCCR2A = _BV(WGM21) | _BV(WGM20);   // fast PWM, OC2A disconnected for now
  TCCR2B = PWM_PRESCALER_BITS;
  OCR2A  = 0;
}

void setDuty(float d) {
  if (d <= 0.002f) {                  // true 0 %: disconnect PWM, drive low
    TCCR2A &= ~_BV(COM2A1);
    digitalWrite(M2_PIN, LOW);
    return;
  }
  if (d > 1.0f) d = 1.0f;
  OCR2A = (uint8_t)(d * 255.0f + 0.5f);
  TCCR2A |= _BV(COM2A1);              // connect OC2A (D10)
}

// ======================= Load 2: 5 V buck converter (PI) =======================
// Retargeted for this Mega: gate drive on D8 = OC4C (Timer4), feedback on A3 through a
// 100k/100k divider. Timer4 is separate from Timer2 (D9/D10, Load 1), so the two
// converters do not interfere with each other.
//
// The loop runs every 2 ms (L2_TS_US). load2Service() is called from loop() AND from inside the
// ADC sampling loop below, so the long 64-sample Load 1 reads never starve it.
#if !defined(__AVR_ATmega2560__)
#error "Load 2 PWM uses Timer4 on pin 8, which needs an Arduino Mega 2560"
#endif

const int   L2_PWM_PIN    = 8;        // OC4C
const int   L2_VOUT_PIN   = A3;
const float L2_F_SW       = 2000.0f;  // Hz
const float L2_VREF_FINAL = 5.0f;     // V, Load 2 setpoint
const float L2_T_RAMP     = 0.8f;     // s, soft-start ramp 0 -> 5 V
const float L2_KP         = 0.08f;     // same tuning as Fixed10V_Load2.ino
const float L2_KI         = 0.6f;     // per second
const float L2_D_MIN      = 0.0f;
const float L2_D_MAX      = 0.95f;
const uint32_t L2_TS_US   = 2000;     // control period: 500 Hz (1 kHz used ~90 % of the CPU and starved Load 1)
const float L2_TS         = L2_TS_US * 1e-6f;
const float L2_ADC_VREF   = 5.06f;    // V. MEASURE the Mega's 5V pin with a meter and put the real value here
const float L2_DIV_RATIO  = 2.0f;     // (100k + 100k) / 100k
const float L2_TRIP_ON    = 6.0f;     // V, overvoltage trip: duty forced to 0 above this
const float L2_TRIP_OFF   = 5.5f;     // V, trip resets below this (hysteresis)
const float L2_BAND       = 0.02f;    // settling band: +/-2 % of the final setpoint
const uint8_t L2_RIPPLE_N = 32;       // raw samples per ripple burst

uint16_t l2Top;
float    l2Integ = 0.0f, l2Duty = 0.0f, l2Vref = 0.0f, l2Vout = 0.0f;
float    l2LogV = 0.0f;       // mean of the 32-sample burst in load2RippleMV(): what the log shows as Vout2_V
bool     l2Tripped = false;
bool     load2Enabled = false;
uint32_t l2Last = 0, l2Start = 0;
bool     l2InBand = false;            // Vout2 currently inside the +/-2 % band
long     l2SettleMs = -1;             // ms (since Load 2 start) when it last entered the band; -1 = outside
float    l2Peak = 0.0f;               // highest Vout2 since start (V)

void load2SetDuty(float d) {
  if (d < 0.0f) d = 0.0f;
  if (d > 1.0f) d = 1.0f;
  if (d <= 0.0f) {
    TCCR4A &= ~_BV(COM4C1);
    digitalWrite(L2_PWM_PIN, LOW);
    OCR4C = 0;
    return;
  }
  OCR4C = (uint16_t)(d * (l2Top + 1));
  TCCR4A |= _BV(COM4C1);
}

void load2Begin() {
  pinMode(L2_PWM_PIN, OUTPUT);
  digitalWrite(L2_PWM_PIN, LOW);
  // Timer4: fast PWM mode 14 (TOP = ICR4), non-inverting on OC4C (D8), no prescaler
  // f_PWM = 16 MHz / (TOP + 1); TOP = 7999 gives 2 kHz with 8000 duty levels
  l2Top = (uint16_t)(F_CPU / L2_F_SW) - 1;
  TCCR4A = 0; TCCR4B = 0; TCNT4 = 0;
  ICR4   = l2Top;
  OCR4C  = 0;                               // start with the MOSFET off
  TCCR4A = _BV(WGM41);
  TCCR4B = _BV(WGM43) | _BV(WGM42) | _BV(CS40);
  l2Start = micros();
  l2Last  = l2Start;
}

void startLoad2() {
  if (load2Enabled) return;
  l2Integ = l2Duty = l2Vref = l2Peak = 0.0f;
  l2Tripped = false;
  l2InBand = false;
  l2SettleMs = -1;
  l2Start = l2Last = micros();
  load2Enabled = true;
}

void stopLoad2() {
  load2Enabled = false;
  load2SetDuty(0.0f);
  l2Integ = l2Duty = l2Vref = 0.0f;
  l2Tripped = false;
  l2InBand = false;
  l2SettleMs = -1;
}

void load2Service() {
  if (!load2Enabled) return;
  uint32_t now = micros();
  if ((uint32_t)(now - l2Last) < L2_TS_US) return;     // not due yet
  l2Last += L2_TS_US;

  // Ramp -> saturation: soft-start reference
  float t = (uint32_t)(now - l2Start) * 1e-6f;
  l2Vref = L2_VREF_FINAL * t / L2_T_RAMP;
  if (l2Vref > L2_VREF_FINAL) l2Vref = L2_VREF_FINAL;

  // Feedback: 4-sample average. The first conversion is thrown away because the ADC
  // multiplexer was most likely on another channel (A0..A2) a moment ago.
  analogRead(L2_VOUT_PIN);
  uint16_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += analogRead(L2_VOUT_PIN);
  l2Vout = (sum / 4.0f) * L2_ADC_VREF / 1023.0f * L2_DIV_RATIO;

  // Settling-time tracker: remember when Vout2 last ENTERED the +/-2 % band
  bool inBand = fabsf(l2Vout - L2_VREF_FINAL) <= L2_BAND * L2_VREF_FINAL;
  if (inBand && !l2InBand) l2SettleMs = (long)((uint32_t)(now - l2Start) / 1000UL);
  if (!inBand) l2SettleMs = -1;
  l2InBand = inBand;
  if (l2Vout > l2Peak) l2Peak = l2Vout;

  // Software overvoltage trip with hysteresis
  if (l2Vout >= L2_TRIP_ON)  l2Tripped = true;
  if (l2Vout <= L2_TRIP_OFF) l2Tripped = false;

  // PI with output limits and clamping anti-windup
  float e = l2Vref - l2Vout;
  float u = L2_KP * e + l2Integ + L2_KI * e * L2_TS;
  bool satHigh = (u > L2_D_MAX) && (e > 0.0f);
  bool satLow  = (u < L2_D_MIN) && (e < 0.0f);
  if (!satHigh && !satLow) l2Integ += L2_KI * e * L2_TS;
  l2Duty = u;
  if (l2Duty > L2_D_MAX) l2Duty = L2_D_MAX;
  if (l2Duty < L2_D_MIN) l2Duty = L2_D_MIN;
  if (l2Tripped) l2Duty = 0.0f;

  load2SetDuty(l2Duty);
}

// Ripple estimate: peak-to-peak of a burst of raw (un-averaged) ADC samples of Vout2.
// One ADC step is ~10 mV at the output and the samples are ~0.1 ms apart, so this is a rough
// estimate only. An RC filter on A3 would hide the ripple from the Arduino.
float load2RippleMV() {
  uint16_t lo = 1023, hi = 0;
  uint32_t sum = 0;
  analogRead(L2_VOUT_PIN);                  // discard: the mux may just have switched channel
  for (uint8_t i = 0; i < L2_RIPPLE_N; i++) {
    uint16_t v = analogRead(L2_VOUT_PIN);
    if (v < lo) lo = v;
    if (v > hi) hi = v;
    sum += v;
    load2Service();                         // keep Load 2's control loop running
  }
  // Log the MEAN of the burst: a single reading can sit anywhere inside the 2 kHz ripple.
  l2LogV = (sum / (float)L2_RIPPLE_N) * L2_ADC_VREF / 1023.0f * L2_DIV_RATIO;
  return (hi - lo) * L2_ADC_VREF / 1023.0f * L2_DIV_RATIO * 1000.0f;   // p-p in mV
}

// ---------------- ADC helper ----------------
// Calls load2Service() between samples so Load 2's control loop keeps running.
// Also remembers the raw min/max of the call (first sample skipped: the mux may just have
// switched channel) so the log can report ripple without any extra ADC time.
uint16_t adcLo = 0, adcHi = 0;

float readADC(int pin, int n = 64) {
  long t = 0;
  uint16_t lo = 1023, hi = 0;
  for (int i = 0; i < n; i++) {
    uint16_t v = analogRead(pin);
    t += v;
    if (i > 0) { if (v < lo) lo = v; if (v > hi) hi = v; }
    load2Service();
  }
  adcLo = lo; adcHi = hi;
  return (t / (float)n) * 5.0f / 1023.0f;
}

// p-p in volts at the measured node (scale = divider ratio x cal) of the last readADC() call
float lastPP(float scale) { return (adcHi >= adcLo) ? (adcHi - adcLo) * 5.0f / 1023.0f * scale : 0.0f; }

// ---------------- MPPT controller ----------------
class MPPTController {
public:
  struct Result {
    float D;
    int   stateLog;
    int   triggerLog;
    float powerChangeLog;
    float centerLog, plusLog, minusLog;
  };

  MPPTController() { reset(); }

  void reset() {
    duty = 0.0f;
    bestDuty = 0.0f;
    bestPower = 0.0f;
    plusPower = 0.0f;

    state = 0;
    direction = 0.0f;
    count = 0;
    powerSum = 0.0f;

    holdPower = -1.0f;
    holdCurrent = 0.0f;
    startup = 0;

    phase = 0;
    stepSize = COARSE_STEP;
  }

  int getPhase() const { return phase; }

  Result update(float Vpv, float Ipv) {
    Result out;
    out.triggerLog = 0;
    out.powerChangeLog = 0.0f;
    out.centerLog = NAN;
    out.plusLog = NAN;
    out.minusLog = NAN;

    // Fast acquisition vs fine measurement
    int Nskip = (phase == 0) ? 1 : 2;
    int Navg  = (phase == 0) ? 2 : 3;

    // Startup delay
    if (startup < STARTUP_SAMPLES) {
      startup++;
      out.D = 0.0f;
      out.stateLog = 0;
      return out;
    }

    // Measure power
    float P = fmaxf(0.0f, Vpv * Ipv);
    count++;

    if (count <= Nskip) return finish(out);

    powerSum += P;

    if (count < Nskip + Navg) return finish(out);

    float Pavg = powerSum / Navg;
    count = 0;
    powerSum = 0.0f;

    // ----- State 0: Centre -----
    if (state == 0) {

      bestDuty = duty;
      bestPower = Pavg;

      duty = fminf(bestDuty + stepSize, DMAX);
      state = 1;

    // ----- State 1: Higher duty -----
    } else if (state == 1) {

      plusPower = Pavg;

      duty = fmaxf(bestDuty - stepSize, DMIN);
      state = 2;

    // ----- State 2: Compare -----
    } else if (state == 2) {

      float minusPower = Pavg;

      out.centerLog = bestPower;
      out.plusLog = plusPower;
      out.minusLog = minusPower;

      // Boundary correction
      if (bestDuty + stepSize > DMAX) {
        bestPower = plusPower;
        plusPower = -1.0f;
      }

      if (bestDuty - stepSize < DMIN) {
        bestPower = minusPower;
        minusPower = -1.0f;
      }

      if (plusPower > bestPower && plusPower >= minusPower) {

        bestDuty = fminf(bestDuty + stepSize, DMAX);
        bestPower = plusPower;
        direction = stepSize;
        state = 3;

      } else if (minusPower > bestPower) {

        bestDuty = fmaxf(bestDuty - stepSize, DMIN);
        bestPower = minusPower;
        direction = -stepSize;
        state = 3;

      } else {
        if (phase == 0) {
          // Coarse search finished: refine nearby
          phase = 1;
          stepSize = FINE_STEP;
          state = 0;
        } else {
          // Fine search finished
          state = 4;
          holdPower = -1.0f;
        }
      }

      duty = bestDuty;

      if (state == 3) {
        duty = clampDuty(bestDuty + direction);
      }

    // ----- State 3: Climb -----
    } else if (state == 3) {

      float powerDrop = (bestPower - Pavg) / fmaxf(bestPower, 0.01f);
      out.powerChangeLog = fmaxf(0.0f, powerDrop);

      if (powerDrop > DROP_THRESHOLD) {

        // Large disturbance during search
        out.triggerLog = 2;

        duty = bestDuty;
        phase = 0;
        stepSize = COARSE_STEP;
        state = 0;

        holdPower = -1.0f;
        holdCurrent = 0.0f;

      } else if (Pavg > bestPower) {

        // Continue in the improving direction
        bestPower = Pavg;
        bestDuty = duty;

        float nextDuty = clampDuty(duty + direction);

        if (nextDuty == duty) {
          if (phase == 0) {
            phase = 1;
            stepSize = FINE_STEP;
            state = 0;
          } else {
            state = 4;
            holdPower = -1.0f;
          }
        } else {
          duty = nextDuty;
        }

      } else {

        // Passed the peak: return to best point
        duty = bestDuty;

        if (phase == 0) {
          phase = 1;
          stepSize = FINE_STEP;
          state = 0;
        } else {
          state = 4;
          holdPower = -1.0f;
        }
      }

    // ----- State 4: Hold -----
    } else {

      duty = bestDuty;

      if (holdPower < 0.0f) {
        holdPower = Pavg;
        holdCurrent = Ipv;
      }

      float change = fabsf(Pavg - holdPower) / fmaxf(holdPower, 0.01f);
      out.powerChangeLog = change;

      if (change > CHANGE_THRESHOLD) {

        out.triggerLog = 1;

        // Feed-forward estimate
        if (holdCurrent > 0.01f && Ipv > 0.01f) {
          duty = 1.0f - (1.0f - bestDuty) * sqrtf(holdCurrent / Ipv);
          duty = clampDuty(duty);
        }

        // Restart with fast search
        phase = 0;
        stepSize = COARSE_STEP;
        state = 0;

        holdPower = -1.0f;
        holdCurrent = 0.0f;
      }
    }

    return finish(out);
  }

private:
  static constexpr float DMIN = 0.0f;
  static constexpr float DMAX = 0.27f;

  static constexpr float COARSE_STEP = 0.03f;
  static constexpr float FINE_STEP   = 0.01f;

  static constexpr int   STARTUP_SAMPLES = 0;
  static constexpr float DROP_THRESHOLD   = 0.20f;
  static constexpr float CHANGE_THRESHOLD = 0.05f;

  float duty, bestDuty, bestPower, plusPower;
  int   state;
  float direction;
  int   count;
  float powerSum;
  float holdPower, holdCurrent;
  int   startup;
  int   phase;
  float stepSize;

  float clampDuty(float v) { return fminf(fmaxf(v, DMIN), DMAX); }

  Result finish(Result &out) {
    out.D = duty;
    out.stateLog = state;
    return out;
  }
};

// ---------------- Main sketch ----------------
MPPTController mppt;
unsigned long lastTick = 0;
bool load1Enabled = false;
unsigned long nextIdleLog = 0;
float pk1 = 0.0f;                      // highest Load 1 Vout seen since start (V)

// One CSV row (the Load 2 ripple burst is taken here, just before printing)
void logRow(unsigned long now, float Vpv, float Ipv, float D, int st, int ph, int trig,
            float Vo, float rip1, float ripV, float ripI) {
  // load2Service() is called between prints: Serial.print blocks when the 64-byte TX buffer is
  // full, and a whole row used to freeze Load 2's control loop for ~5 ms.
  float rip2 = load2RippleMV();
  Serial.print(now);                 Serial.print(',');  load2Service();
  Serial.print(Vpv, 3);              Serial.print(',');  load2Service();
  Serial.print(Ipv * 1000.0f, 2);    Serial.print(',');  load2Service();
  Serial.print(Vpv * Ipv, 4);        Serial.print(',');  load2Service();
  Serial.print(D, 4);                Serial.print(',');  load2Service();
  Serial.print(st);                  Serial.print(',');  load2Service();
  Serial.print(ph);                  Serial.print(',');  load2Service();
  Serial.print(trig);                Serial.print(',');  load2Service();
  Serial.print(Vo, 3);               Serial.print(',');  load2Service();
  Serial.print(l2LogV, 3);           Serial.print(',');  load2Service();
  Serial.print(l2Vref, 3);           Serial.print(',');  load2Service();
  Serial.print(l2Duty, 4);           Serial.print(',');  load2Service();
  Serial.print(l2Tripped ? 1 : 0);   Serial.print(',');  load2Service();
  Serial.print(rip2, 1);             Serial.print(',');  load2Service();
  Serial.print(l2SettleMs);          Serial.print(',');  load2Service();
  Serial.print(rip1, 3);             Serial.print(',');  load2Service();
  Serial.print(ripV, 3);             Serial.print(',');  load2Service();
  Serial.print(ripI, 2);             Serial.print(',');  load2Service();
  Serial.print(pk1, 3);              Serial.print(',');  load2Service();
  Serial.println(l2Peak, 3);  load2Service();
}

// Row for the start-up wait, before M1 is turned on and MPPT runs (state 0, D = 0).
void logIdleRow() {
  float Vo  = readADC(OUT_V_PIN, 4) * DIVIDER_RATIO * VOLTAGE_CAL;
  float Ipv = fmaxf(0.0f, (readADC(PV_I_PIN, 4) - V0) / K);
  float Vpv = readADC(PV_V_PIN, 4) * DIVIDER_RATIO * VOLTAGE_CAL;
  if (Vo > pk1) pk1 = Vo;
  logRow(millis(), Vpv, Ipv, 0.0f, 0, 0, 0, Vo, 0.0f, 0.0f, 0.0f);   // no ripple data while idle
}

void setup() {
  pinMode(M1_PIN, OUTPUT);
  digitalWrite(M1_PIN, LOW);
  setupPWM();

  Serial.begin(115200);
  Serial.println(F("# MPPT P&O + Load 2 buck: M1 on, M2 PWM on D10, Load 2 on D8/A3"));
  Serial.println(F("t_ms,Vpv_V,Ipv_mA,P_W,D,state,phase,trig,Vout_V,Vout2_V,Vref2_V,D2,trip2,rip2_mV,ts2_ms,rip1_V,ripPV_V,ripI_mA,pk1_V,pk2_V"));

  load2Begin();  // Configure Timer4; both loads remain OFF.
  Serial.println(F("# 1=start L1, 2=stop L1, 3=start L2, 4=stop L2, 5=start both, 0=stop both"));
  nextIdleLog = millis();
}

void startLoad1() {
  if (load1Enabled) return;
  setDuty(0.0f);                     // M2 OFF before enabling M1
  mppt.reset();
  pk1 = 0.0f;
  lastTick = millis();
  load1Enabled = true;
  digitalWrite(M1_PIN, HIGH);       // M1 held ON in MPPT mode
}

void stopLoad1() {
  setDuty(0.0f);                     // stop boost switching first
  digitalWrite(M1_PIN, LOW);
  load1Enabled = false;
  mppt.reset();
  nextIdleLog = millis();
}

void loop() {
  load2Service();
  while (Serial.available() > 0) {
    char command = Serial.read();
    if (command == '1' || command == '5') startLoad1();
    if (command == '2' || command == '0') stopLoad1();
    if (command == '3' || command == '5') startLoad2();
    if (command == '4' || command == '0') stopLoad2();
    load2Service();
  }

  unsigned long now = millis();
  if (!load1Enabled) {
    if ((long)(now - nextIdleLog) >= 0) {
      nextIdleLog = now + LOG_FAST_MS;
      logIdleRow();
    }
    return;
  }
  if (now - lastTick < TS_MS) return;
  lastTick += TS_MS;

  float v1  = readADC(PV_I_PIN);
  float ripI = lastPP(1.0f) / K * 1000.0f;                   // panel current p-p (mA)
  float Ipv = fmaxf(0.0f, (v1 - V0) / K);
  float Vpv = readADC(PV_V_PIN)  * DIVIDER_RATIO * VOLTAGE_CAL;
  float ripV = lastPP(DIVIDER_RATIO * VOLTAGE_CAL);          // panel voltage p-p (V)
  float Vo  = readADC(OUT_V_PIN) * DIVIDER_RATIO * VOLTAGE_CAL;
  float rip1 = lastPP(DIVIDER_RATIO * VOLTAGE_CAL);          // Load 1 Vout p-p (V)
  if (Vo > pk1) pk1 = Vo;

  // Software over-voltage guard: stop boosting and restart the search
  if (Vo > VOUT_MAX) {
    setDuty(0.0f);
    mppt.reset();
    Serial.print(F("# VOUT LIMIT Vout=")); Serial.println(Vo, 2);
    return;
  }

  MPPTController::Result r = mppt.update(Vpv, Ipv);
  setDuty(r.D);

  logRow(now, Vpv, Ipv, r.D, r.stateLog, mppt.getPhase(), r.triggerLog, Vo, rip1, ripV, ripI);
}
