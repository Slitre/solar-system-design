// Fixed10V_Load2_DualSettling.ino
// Load 1 fixed 10 V mode + Load 2 5 V buck, together, on one Arduino Mega 2560.
//
// Load 1: M2 stays OFF, M1 is PWM-switched by a PI controller that holds Load 1 at 10 V.
//         PI gains are KP / KI below; output limited to 0..0.95 with clamping anti-windup.
// Load 2: 5 V buck with PI control (gains L2_KP / L2_KI below, 500 Hz loop, 0.8 s soft start).
//
// Logging: CSV timestamps are millis() since Arduino boot. Load 2 also gets two on-board measurements, logged every row:
//   ts2_ms  = settling time: ms since Load 2 started at which Vout2 last entered the
//             +/-2 % band (4.9 .. 5.1 V) and has stayed there. -1 = not inside the band now.
//   rip2_mV = ripple estimate: peak-to-peak of a burst of raw ADC samples of Vout2.
//             Rough only (see load2RippleMV): use a scope for the real switching ripple.
//
// Pins:  A0 = PV voltage divider (47k/10k)     A1 = LM324 current sense (log only)
//        A2 = Load 1 output voltage divider (47k/10k)
//        A3 = Load 2 output divider (100k/100k)
//        D9 = M1 gate drive (Timer2, OC2B)     D10 = M2 (held LOW)
//        D8 = Load 2 buck gate drive (Timer4, OC4C, 2 kHz)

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
const float K  = 8.4f;      // V/A   (current sensor slope, calibrated against a meter)
const float V0 = 0.080f;    // V     (A1 at zero current, supply on)

// ---------------- PI settings ----------------
const float VREF   = 10.0f;               // V, Load 1 target
const float KP     = 0.01f;
const float KI     = 0.2f;                // per second
const float D_MIN  = 0.0f;
const float D_MAX  = 0.95f;
const unsigned long TS_MS = 20;           // PI sample time (20 ms)
const float VOUT_MAX = 20.5f;             // software output limit (delete if not wanted)
// Both loads start OFF. Serial: 1/2 start/stop L1, 3/4 start/stop L2, 5/0 start/stop both.
// Log period while Load 1 is OFF (including any Load 2 startup ramp).
// Once Load 1 is running the log period is 100 ms.
const unsigned long LOG_FAST_MS = 20;

// ---------------- PWM on D9 (Timer2, fast PWM, 8-bit) ----------------
// Prescaler bits for TCCR2B (CS22:CS20) and resulting PWM frequency:
//   0x01 = /1    62.5 kHz      0x02 = /8    7.81 kHz
//   0x03 = /32   1.95 kHz      0x04 = /64   976 Hz   (default here, ~1 kHz)
//   0x05 = /128  488 Hz        0x06 = /256  244 Hz   0x07 = /1024  61 Hz
// Set this to the switching frequency your converter is designed for.
const uint8_t PWM_PRESCALER_BITS = 0x04;

void setupPWM() {
  pinMode(M1_PIN, OUTPUT);
  pinMode(M2_PIN, OUTPUT);
  digitalWrite(M1_PIN, LOW);
  digitalWrite(M2_PIN, LOW);
  TCCR2A = _BV(WGM21) | _BV(WGM20);   // fast PWM, outputs disconnected for now
  TCCR2B = PWM_PRESCALER_BITS;
  OCR2A = 0;
  OCR2B = 0;
}

// D9 HIGH = M1 ON (the BD139 stage inverts), so duty = M1 on-time.
void setM1Duty(float d) {
  if (d <= 0.002f) {                  // fully OFF
    TCCR2A &= ~_BV(COM2B1);
    digitalWrite(M1_PIN, LOW);
    return;
  }
  if (d >= 0.998f) {                  // fully ON
    TCCR2A &= ~_BV(COM2B1);
    digitalWrite(M1_PIN, HIGH);
    return;
  }
  OCR2B = (uint8_t)(d * 255.0f + 0.5f);
  TCCR2A |= _BV(COM2B1);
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
const float L2_KP         = 0.08f;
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

  // Settling-time tracker: remember when Vout2 last ENTERED the +/-2 % band. If it leaves
  // the band again the result is cleared (-1) and measured afresh on the next entry.
  bool inBand = fabsf(l2Vout - L2_VREF_FINAL) <= L2_BAND * L2_VREF_FINAL;
  if (inBand && !l2InBand) l2SettleMs = (long)((uint32_t)(now - l2Start) / 1000UL);
  if (!inBand) l2SettleMs = -1;
  l2InBand = inBand;
  if (l2Vout > l2Peak) l2Peak = l2Vout;            // highest Vout2 since start (for overshoot)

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
// Limits to keep in mind:
//   - one ADC step is about 10 mV at the output (5.06 V / 1023 x 2), so the result moves in
//     ~10 mV steps and noise alone gives 10-20 mV;
//   - samples are ~0.1 ms apart (about 5 per 2 kHz period), so it can miss part of the peak;
//   - an RC filter on the A3 pin would hide the ripple from the Arduino.
// So treat it as an estimate and check the real switching ripple on a scope.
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

float readADC(int pin, int n = 32) {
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

// Envelope (lowest low, highest high) of the raw samples over one log interval (100 ms).
struct RippleWindow {
  uint16_t lo, hi;
  RippleWindow() { clear(); }
  void clear() { lo = 1023; hi = 0; }
  void add() { if (adcLo < lo) lo = adcLo; if (adcHi > hi) hi = adcHi; }
  // peak-to-peak in volts at the measured node (scale = divider ratio x cal), 0 if empty
  float pp(float scale) const { return (hi >= lo) ? (hi - lo) * 5.0f / 1023.0f * scale : 0.0f; }
};
RippleWindow wVo, wVpv, wIpv;
float pk1 = 0.0f;                      // highest Load 1 Vout seen since start (V)

// ---------------- PI controller ----------------
// Parallel PI, forward-Euler integrator, output limits with clamping anti-windup
// (same as the Simulink Discrete PID block settings).
class PIController {
public:
  PIController(float kp, float ki, float ts, float umin, float umax)
    : kp_(kp), ki_(ki), ts_(ts), umin_(umin), umax_(umax), integ_(0.0f) {}

  void reset() { integ_ = 0.0f; }
  float integrator() const { return integ_; }

  float update(float err) {
    float uUnsat = kp_ * err + integ_;
    float u = fminf(fmaxf(uUnsat, umin_), umax_);

    // Clamping: stop integrating while saturated and the error pushes further into saturation
    bool windup = (uUnsat > umax_ && err > 0.0f) || (uUnsat < umin_ && err < 0.0f);
    if (!windup) integ_ += ki_ * ts_ * err;
    return u;
  }

private:
  float kp_, ki_, ts_, umin_, umax_, integ_;
};

// ---------------- Main sketch ----------------
PIController pi(KP, KI, TS_MS / 1000.0f, D_MIN, D_MAX);
unsigned long lastTick = 0;
uint8_t logCount = 0;
bool load1Enabled = false;
unsigned long nextIdleLog = 0;

// One CSV row. The Load 2 ripple burst is taken here, just before printing.
// Ripple columns are peak-to-peak over the last 100 ms of raw ADC samples (estimates: see notes
// at load2RippleMV(); the current sensor also has a 1.6 kHz RC filter, so check on a scope).
void logRow(unsigned long now, float Vo, float err, float D, float integ, float Vpv, float Ipv) {
  // load2Service() is called between prints: Serial.print blocks when the 64-byte TX buffer is
  // full, and a whole row used to freeze Load 2's control loop for ~5 ms.
  float rip  = load2RippleMV();
  float rip1 = wVo.pp(DIVIDER_RATIO * VOLTAGE_CAL);            // Load 1 Vout p-p (V)
  float ripV = wVpv.pp(DIVIDER_RATIO * VOLTAGE_CAL);           // panel voltage p-p (V)
  float ripI = wIpv.pp(1.0f) / K * 1000.0f;                    // panel current p-p (mA)
  wVo.clear(); wVpv.clear(); wIpv.clear();
  // CSV line: t_ms,Vref_V,Vout_V,err_V,D,integrator,Vpv_V,Ipv_mA,Vout2_V,Vref2_V,D2,trip2,
  //           rip2_mV,ts2_ms,rip1_V,ripPV_V,ripI_mA,pk1_V,pk2_V
  Serial.print(now);               Serial.print(',');  load2Service();
  Serial.print(VREF, 3);           Serial.print(',');  load2Service();
  Serial.print(Vo, 3);             Serial.print(',');  load2Service();
  Serial.print(err, 3);            Serial.print(',');  load2Service();
  Serial.print(D, 4);              Serial.print(',');  load2Service();
  Serial.print(integ, 4);          Serial.print(',');  load2Service();
  Serial.print(Vpv, 3);            Serial.print(',');  load2Service();
  Serial.print(Ipv * 1000.0f, 2);  Serial.print(',');  load2Service();
  Serial.print(l2LogV, 3);         Serial.print(',');  load2Service();
  Serial.print(l2Vref, 3);         Serial.print(',');  load2Service();
  Serial.print(l2Duty, 4);         Serial.print(',');  load2Service();
  Serial.print(l2Tripped ? 1 : 0); Serial.print(',');  load2Service();
  Serial.print(rip, 1);            Serial.print(',');  load2Service();
  Serial.print(l2SettleMs);        Serial.print(',');  load2Service();
  Serial.print(rip1, 3);           Serial.print(',');  load2Service();
  Serial.print(ripV, 3);           Serial.print(',');  load2Service();
  Serial.print(ripI, 2);           Serial.print(',');  load2Service();
  Serial.print(pk1, 3);            Serial.print(',');  load2Service();
  Serial.println(l2Peak, 3);  load2Service();
}

// Row for the start-up wait, before Load 1 runs: Load 1 columns show its idle state (D = 0).
void logIdleRow() {
  float Vo  = readADC(OUT_V_PIN, 4) * DIVIDER_RATIO * VOLTAGE_CAL;
  float Ipv = fmaxf(0.0f, (readADC(PV_I_PIN, 4) - V0) / K);
  float Vpv = readADC(PV_V_PIN, 4) * DIVIDER_RATIO * VOLTAGE_CAL;
  if (Vo > pk1) pk1 = Vo;
  logRow(millis(), Vo, VREF - Vo, 0.0f, 0.0f, Vpv, Ipv);   // ripple windows are empty here -> 0
}

void setup() {
  setupPWM();                          // M1 and M2 both OFF
  Serial.begin(115200);
  Serial.println(F("# Fixed 10 V mode + Load 2 buck: M1 PWM (D9), M2 off, Load 2 on D8/A3"));
  Serial.println(F("t_ms,Vref_V,Vout_V,err_V,D,integrator,Vpv_V,Ipv_mA,Vout2_V,Vref2_V,D2,trip2,rip2_mV,ts2_ms,rip1_V,ripPV_V,ripI_mA,pk1_V,pk2_V"));

  load2Begin();                        // Configure Timer4; Load 2 remains OFF

  Serial.println(F("# 1=start L1, 2=stop L1, 3=start L2, 4=stop L2, 5=start both, 0=stop both"));
  nextIdleLog = millis();
}

void loop() {
  load2Service();                      // keep Load 2 regulating even with Load 1 OFF

  while (Serial.available() > 0) {
    char command = Serial.read();
    if ((command == '1' || command == '5') && !load1Enabled) {
      pi.reset();
      wVo.clear(); wVpv.clear(); wIpv.clear();
      pk1 = 0.0f;
      logCount = 0;
      lastTick = millis() - TS_MS;
      load1Enabled = true;
    }
    if (command == '2' || command == '0') {
      setM1Duty(0.0f);
      pi.reset();
      wVo.clear(); wVpv.clear(); wIpv.clear();
      load1Enabled = false;
      nextIdleLog = millis();
    }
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

  // 32 samples (several PWM periods, even with Load 2 taking its share of the CPU) average the ripple
  float Vo = readADC(OUT_V_PIN) * DIVIDER_RATIO * VOLTAGE_CAL;
  wVo.add();                           // raw min/max of this read, for the ripple column
  if (Vo > pk1) pk1 = Vo;

  if (Vo > VOUT_MAX) {                 // over-voltage guard
    setM1Duty(0.0f);
    pi.reset();
    Serial.print(F("# VOUT LIMIT Vout=")); Serial.println(Vo, 2);
    return;
  }

  float err = VREF - Vo;
  float D = pi.update(err);
  setM1Duty(D);

  // Log every 100 ms (every 5th step). Read PV values only then, with fewer samples.
  if (++logCount >= (100 / TS_MS)) {
    logCount = 0;
    float Ipv = fmaxf(0.0f, (readADC(PV_I_PIN, 16) - V0) / K);
    wIpv.add();
    float Vpv = readADC(PV_V_PIN, 16) * DIVIDER_RATIO * VOLTAGE_CAL;
    wVpv.add();
    logRow(now, Vo, err, D, pi.integrator(), Vpv, Ipv);
  }
}
