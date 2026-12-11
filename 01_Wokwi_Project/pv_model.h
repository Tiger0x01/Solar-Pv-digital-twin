// pv_model.h - single-diode PV model, shared by the ESP32 firmware and the host test.
// No Arduino dependencies: plain C++ / math.h only.
//
// Model (one diode, series + shunt resistance), temperatures in Celsius:
//   I = IL - I0*(exp((V + I*Rs)/a) - 1) - (V + I*Rs)/Rsh ,   a = n*Ns*k*T/q
//   IL = (G/Gref)*(Isc_ref + alpha_Isc*(Tc - 25))
//   I0 = I0_ref*(Tk/Tref)^3*exp( (q*Eg/(n*k))*(1/Tref - 1/Tk) )
//   I0_ref chosen so that the model gives Voc_ref at 1000 W/m2, 25 C.
#pragma once
#include <math.h>

static const float PV_Q  = 1.602176634e-19f;
static const float PV_K  = 1.380649e-23f;
static const float PV_TREF_K = 298.15f;
static const float PV_GREF   = 1000.0f;

struct PvParams {
  float Ns;       // cells in series
  float n;        // ideality factor (per cell)
  float Rs;       // series resistance  [ohm]
  float Rsh;      // shunt resistance   [ohm]
  float IscRef;   // short-circuit current at 1000 W/m2, 25 C [A]
  float VocRef;   // open-circuit voltage at 1000 W/m2, 25 C   [V]
  float alphaIsc; // temperature coefficient of Isc [A/K]
  float Eg;       // band gap [eV]
};

struct PvPoint {
  float V;
  float I;
  float P;
};

static inline float pvThermalVoltage(const PvParams &p, float Tc) {
  return p.n * p.Ns * PV_K * (Tc + 273.15f) / PV_Q;
}

static inline float pvPhotoCurrent(const PvParams &p, float G, float Tc) {
  float il = (G / PV_GREF) * (p.IscRef + p.alphaIsc * (Tc - 25.0f));
  return il < 0.0f ? 0.0f : il;
}

// Reference saturation current, calibrated so the model reproduces Voc_ref.
static inline float pvI0Ref(const PvParams &p) {
  float a  = pvThermalVoltage(p, 25.0f);
  float il = p.IscRef;
  float x  = p.VocRef / a;
  if (x > 80.0f) x = 80.0f;             // keep exp() finite
  float den = expf(x) - 1.0f;
  float i0  = (il - p.VocRef / p.Rsh) / den;
  return i0 > 0.0f ? i0 : 1e-12f;
}

static inline float pvSaturationCurrent(const PvParams &p, float Tc) {
  float i0ref = pvI0Ref(p);
  float tk  = Tc + 273.15f;
  float r   = tk / PV_TREF_K;
  float ex  = (PV_Q * p.Eg / (p.n * PV_K)) * (1.0f / PV_TREF_K - 1.0f / tk);
  if (ex > 80.0f) ex = 80.0f;
  return i0ref * r * r * r * expf(ex);
}

// Diode current function: f(I) = model current minus I. Monotonic decreasing in I.
static inline float pvCurrentResidual(const PvParams &p, float V, float I,
                                      float il, float i0, float a) {
  float vd = V + I * p.Rs;
  float e  = vd / a;
  if (e > 80.0f) e = 80.0f;              // clamp to avoid inf
  return il - i0 * (expf(e) - 1.0f) - vd / p.Rsh - I;
}

// Current the panel delivers at terminal voltage V (bisection, always converges).
static inline float pvCurrentAtV(const PvParams &p, float G, float Tc, float V) {
  float il = pvPhotoCurrent(p, G, Tc);
  float i0 = pvSaturationCurrent(p, Tc);
  float a  = pvThermalVoltage(p, Tc);
  float lo = 0.0f;
  float hi = il * 1.02f + 1e-4f;
  if (pvCurrentResidual(p, V, lo, il, i0, a) <= 0.0f) return 0.0f;  // beyond Voc
  if (pvCurrentResidual(p, V, hi, il, i0, a) >= 0.0f) return hi;
  for (int k = 0; k < 40; k++) {
    float mid = 0.5f * (lo + hi);
    if (pvCurrentResidual(p, V, mid, il, i0, a) > 0.0f) lo = mid; else hi = mid;
  }
  return 0.5f * (lo + hi);
}

static inline float pvPowerAtV(const PvParams &p, float G, float Tc, float V) {
  return V * pvCurrentAtV(p, G, Tc, V);
}

// Open-circuit voltage by bisection on V.
static inline float pvVoc(const PvParams &p, float G, float Tc) {
  float lo = 0.0f, hi = p.Ns * 0.8f + 1.0f;
  for (int k = 0; k < 50; k++) {
    float mid = 0.5f * (lo + hi);
    if (pvCurrentAtV(p, G, Tc, mid) > 1e-5f) lo = mid; else hi = mid;
  }
  return 0.5f * (lo + hi);
}

// Maximum power point by a dense sweep of the I-V curve (robust, no Newton).
static inline PvPoint pvMpp(const PvParams &p, float G, float Tc, int steps = 200) {
  PvPoint best = {0.0f, 0.0f, 0.0f};
  float voc = pvVoc(p, G, Tc);
  if (voc <= 0.0f || G <= 1.0f) return best;
  for (int k = 1; k <= steps; k++) {
    float v = voc * (float)k / (float)steps;
    float i = pvCurrentAtV(p, G, Tc, v);
    float pw = v * i;
    if (pw > best.P) { best.V = v; best.I = i; best.P = pw; }
  }
  return best;
}

// Fill a curve buffer of n points from 0 V to Voc (inclusive).
static inline void pvCurve(const PvParams &p, float G, float Tc,
                           float *vOut, float *iOut, int n) {
  float voc = pvVoc(p, G, Tc);
  for (int k = 0; k < n; k++) {
    float v = (n > 1) ? voc * (float)k / (float)(n - 1) : 0.0f;
    vOut[k] = v;
    iOut[k] = pvCurrentAtV(p, G, Tc, v);
  }
}

// Operating point of the panel feeding a resistive load R: solve I(V) = V/R.
static inline PvPoint pvOperatingPoint(const PvParams &p, float G, float Tc, float R) {
  PvPoint out = {0.0f, 0.0f, 0.0f};
  if (R <= 0.0f) return out;
  float lo = 0.0f, hi = pvVoc(p, G, Tc);
  for (int k = 0; k < 50; k++) {
    float mid = 0.5f * (lo + hi);
    float g = pvCurrentAtV(p, G, Tc, mid) - mid / R;
    if (g > 0.0f) lo = mid; else hi = mid;
  }
  out.V = 0.5f * (lo + hi);
  out.I = out.V / R;
  out.P = out.V * out.I;
  return out;
}
