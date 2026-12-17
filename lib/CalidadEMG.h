// CalidadEMG.h — detector espectral de calidad de ruido para EMG (ventana de 15 s).
//
// Port directo de `evaluar_ventana()` del notebook SpectralNoisedetection:
//   - Welch (Hann 250 muestras, 50 % traslape, nfft 256)
//   - low_frac   : potencia 1–20 Hz / 1–245 Hz            -> movimiento
//   - line_frac  : exceso de 60/120/180/240 Hz sobre su piso local / total -> línea
//   - piso_rms y pend_piso: potencia y pendiente log-log (30–245 Hz) de las
//     sub-ventanas de 0.5 s más silenciosas            -> banda ancha (mal contacto)
//
// Sin dependencias (sólo la STL). Header-only.
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace CalidadEMG {

struct Config {
  double fs = 500.0;
  double ventana_s = 15.0;     // ventana de evaluación
  double paso_s = 5.0;         // cada cuánto se reevalúa
  int nseg = 250;              // sub-ventana de 0.5 s
  int nfft = 256;
  int sentinela = -1;          // lectura fallida del ADC
  int adc_max = 1023;
  double line_f = 60.0, line_bw = 2.5;
  double mov_lo = 1, mov_hi = 20;
  double emg_lo = 20, emg_hi = 245;
  double tot_lo = 1, tot_hi = 245;
  double fit_lo = 30, fit_hi = 245;
  // Sin señal
  double min_std = 0.5, max_frac_sent = 0.2, max_sat = 0.05;
  // Umbrales (provisionales, los mismos del notebook: calibrar con datos reales)
  double mov_alto = 0.50;
  double linea_alto = 0.30;
  double pend_plana = -0.5;
  double rms_piso_max = 6.0;   // cuentas RMS: depende del hardware
  double nivel_medio = 0.4, nivel_alto = 1.0;
};

enum class Clase : uint8_t { SinSenal, Limpia, Movimiento, Linea60, BandaAncha };
enum class Nivel : uint8_t { SinSenal, Bajo, Medio, Alto };
enum class Causa : uint8_t { Ninguna, Movimiento, Linea60, BandaAncha };

inline const char* nombre(Clase c) {
  switch (c) {
    case Clase::SinSenal: return "SinSenal";
    case Clase::Limpia: return "Limpia";
    case Clase::Movimiento: return "Movimiento";
    case Clase::Linea60: return "Linea60";
    case Clase::BandaAncha: return "BandaAncha";
  }
  return "?";
}

struct Resultado {
  Clase clase = Clase::SinSenal;
  Nivel nivel = Nivel::SinSenal;
  Causa causa = Causa::Ninguna;   // término dominante del índice (si nivel >= Medio)
  int score = -1;                 // 0..100, -1 = sin señal
  double indice = NAN;
  double low_frac = NAN, line_frac = NAN, piso_rms = NAN, pend_piso = NAN;
  double contraste_db = NAN, p_total = NAN;
  double std = 0, frac_sent = 0, sat = 0;
};

// ---------------------------------------------------------------- DSP básico
namespace detail {

constexpr double PI = 3.14159265358979323846;   // M_PI no existe con -std=c++NN estricto

inline void fft(std::vector<std::complex<double>>& a) {
  const size_t n = a.size();
  for (size_t i = 1, j = 0; i < n; i++) {
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) std::swap(a[i], a[j]);
  }
  for (size_t len = 2; len <= n; len <<= 1) {
    const double ang = -2 * PI / (double)len;
    const std::complex<double> wl(std::cos(ang), std::sin(ang));
    for (size_t i = 0; i < n; i += len) {
      std::complex<double> w(1);
      for (size_t k = 0; k < len / 2; k++) {
        auto u = a[i + k], v = a[i + k + len / 2] * w;
        a[i + k] = u + v;
        a[i + k + len / 2] = u - v;
        w *= wl;
      }
    }
  }
}

inline double percentil(std::vector<double> v, double q) {   // como numpy (lineal)
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  const double pos = q / 100.0 * (v.size() - 1);
  const size_t lo = (size_t)std::floor(pos), hi = std::min(lo + 1, v.size() - 1);
  return v[lo] + (v[hi] - v[lo]) * (pos - lo);
}

inline double mediana(std::vector<double> v) { return percentil(std::move(v), 50); }

// Calcula PSDs (densidad, una cara) de segmentos de x. Devuelve n_bins por segmento.
class Psd {
 public:
  explicit Psd(const Config& c) : c_(c), win_(c.nseg), buf_(c.nfft) {
    double s2 = 0;
    for (int i = 0; i < c.nseg; i++) {   // Hann periódica (scipy 'hann')
      win_[i] = 0.5 - 0.5 * std::cos(2 * PI * i / c.nseg);
      s2 += win_[i] * win_[i];
    }
    escala_ = 1.0 / (c.fs * s2);
    nbins_ = c.nfft / 2 + 1;
    f_.resize(nbins_);
    for (int k = 0; k < nbins_; k++) f_[k] = k * c.fs / c.nfft;
  }
  int nbins() const { return nbins_; }
  const std::vector<double>& f() const { return f_; }

  void segmento(const double* x, double* P) {
    double m = 0;
    for (int i = 0; i < c_.nseg; i++) m += x[i];
    m /= c_.nseg;                                            // detrend 'constant'
    std::fill(buf_.begin(), buf_.end(), 0.0);
    for (int i = 0; i < c_.nseg; i++) buf_[i] = (x[i] - m) * win_[i];
    fft(buf_);
    for (int k = 0; k < nbins_; k++) {
      double p = std::norm(buf_[k]) * escala_;
      if (k != 0 && !(c_.nfft % 2 == 0 && k == nbins_ - 1)) p *= 2;
      P[k] = p;
    }
  }

 private:
  const Config& c_;
  std::vector<double> win_;
  std::vector<std::complex<double>> buf_;
  std::vector<double> f_;
  double escala_;
  int nbins_;
};

inline bool enBanda(double f, double lo, double hi) { return f >= lo && f <= hi; }

inline bool esLinea(double f, const Config& c);

// Trapecio sobre los bins de la banda. Si se pasa `sinLinea`, se saltan los bins
// de 60 Hz y armónicos (el trapecio puentea el hueco).
inline double potenciaBanda(const std::vector<double>& f, const double* P, double lo, double hi,
                            const Config* sinLinea = nullptr) {
  double acc = 0, fp = 0, pp = 0;
  bool primero = true;
  for (size_t k = 0; k < f.size(); k++) {
    if (!enBanda(f[k], lo, hi)) continue;
    if (sinLinea && esLinea(f[k], *sinLinea)) continue;
    if (!primero) acc += 0.5 * (P[k] + pp) * (f[k] - fp);
    fp = f[k]; pp = P[k]; primero = false;
  }
  return acc;
}

inline bool esLinea(double f, const Config& c) {
  for (double h = c.line_f; h <= f + c.line_bw; h += c.line_f)
    if (std::fabs(f - h) <= c.line_bw) return true;
  return false;
}

}  // namespace detail

// ------------------------------------------------- evaluación de una ventana
// x: n muestras crudas de UN canal (cuentas ADC, -1 = lectura fallida).
inline Resultado evaluar(const int16_t* x, size_t n, const Config& c) {
  using namespace detail;
  Resultado r;
  size_t nsent = 0, nsat = 0;
  double s = 0, s2 = 0;
  for (size_t i = 0; i < n; i++) {
    if (x[i] == c.sentinela) { nsent++; continue; }
    if (x[i] >= c.adc_max || x[i] == 0) nsat++;
    s += x[i]; s2 += (double)x[i] * x[i];
  }
  const size_t nval = n - nsent;
  r.frac_sent = n ? (double)nsent / n : 1.0;
  r.sat = n ? (double)nsat / n : 0.0;
  if (nval > 0) {
    const double m = s / nval;
    r.std = std::sqrt(std::max(0.0, s2 / nval - m * m));
  }
  if (n < (size_t)c.nseg || r.frac_sent > c.max_frac_sent || r.std < c.min_std || r.sat > c.max_sat)
    return r;                                                  // Sin señal

  // Huecos cortos (-1): interpolación lineal
  std::vector<double> xd(n);
  {
    long prev = -1;
    for (size_t i = 0; i < n; i++) {
      if (x[i] == c.sentinela) continue;
      xd[i] = x[i];
      if (prev >= 0 && (size_t)prev + 1 < i)
        for (size_t k = prev + 1; k < i; k++)
          xd[k] = x[prev] + (x[i] - x[prev]) * double(k - prev) / double(i - prev);
      else if (prev < 0)
        for (size_t k = 0; k < i; k++) xd[k] = x[i];
      prev = (long)i;
    }
    for (size_t k = prev + 1; k < n; k++) xd[k] = x[prev];
  }

  Psd psd(c);
  const int nb = psd.nbins();
  const auto& f = psd.f();
  std::vector<double> Pw(nb, 0.0), Pseg(nb);

  // Welch, 50 % traslape
  int nw = 0;
  for (size_t i = 0; i + c.nseg <= n; i += c.nseg / 2, nw++) {
    psd.segmento(&xd[i], Pseg.data());
    for (int k = 0; k < nb; k++) Pw[k] += Pseg[k];
  }
  for (double& p : Pw) p /= nw;

  // Sub-ventanas sin traslape: piso y actividad
  std::vector<std::vector<double>> Psub;
  std::vector<double> pSub;
  for (size_t i = 0; i + c.nseg <= n; i += c.nseg) {
    psd.segmento(&xd[i], Pseg.data());
    Psub.push_back(Pseg);
    // piso sin 60 Hz: si no, la línea infla el término de banda ancha
    pSub.push_back(potenciaBanda(f, Pseg.data(), c.emg_lo, c.emg_hi, &c));
  }
  const double piso = percentil(pSub, 10), act = percentil(pSub, 90), p25 = percentil(pSub, 25);
  std::vector<double> Ppiso(nb, 0.0);
  int nq = 0;
  for (size_t j = 0; j < Psub.size(); j++)
    if (pSub[j] <= p25) { for (int k = 0; k < nb; k++) Ppiso[k] += Psub[j][k]; nq++; }
  for (double& p : Ppiso) p /= std::max(nq, 1);

  // Pendiente log-log del piso en 30–245 Hz sin bins de línea
  {
    double sx = 0, sy = 0, sxx = 0, sxy = 0; int m = 0;
    for (int k = 0; k < nb; k++) {
      if (!enBanda(f[k], c.fit_lo, c.fit_hi) || esLinea(f[k], c)) continue;
      const double lx = std::log10(f[k]), ly = std::log10(Ppiso[k] + 1e-12);
      sx += lx; sy += ly; sxx += lx * lx; sxy += lx * ly; m++;
    }
    r.pend_piso = (m * sxy - sx * sy) / (m * sxx - sx * sx);
  }

  // Fracciones de potencia
  const double p_total = potenciaBanda(f, Pw.data(), c.tot_lo, c.tot_hi);
  const double p_mov = potenciaBanda(f, Pw.data(), c.mov_lo, c.mov_hi);
  double p_line = 0;
  const double df = f[1] - f[0];
  for (double h = c.line_f; h <= f.back() + c.line_bw; h += c.line_f) {
    std::vector<double> vec;
    for (int k = 0; k < nb; k++) {
      const double d = std::fabs(f[k] - h);
      if (d >= 5 && d <= 15 && !esLinea(f[k], c)) vec.push_back(Pw[k]);
    }
    if (vec.empty()) continue;
    const double fl = mediana(vec);
    for (int k = 0; k < nb; k++)
      if (std::fabs(f[k] - h) <= c.line_bw) p_line += std::max(0.0, Pw[k] - fl) * df;
  }
  r.p_total = p_total;
  r.low_frac = p_total > 0 ? p_mov / p_total : NAN;
  r.line_frac = p_total > 0 ? p_line / p_total : NAN;
  r.piso_rms = std::sqrt(piso);
  r.contraste_db = 10 * std::log10((act + 1e-12) / (piso + 1e-12));

  // Reglas (mismo orden que el notebook)
  const bool plano = r.pend_piso > c.pend_plana;
  if (r.low_frac >= c.mov_alto)                      r.clase = Clase::Movimiento;
  else if (r.line_frac >= c.linea_alto)              r.clase = Clase::Linea60;
  else if (plano && r.piso_rms > c.rms_piso_max)     r.clase = Clase::BandaAncha;
  else                                               r.clase = Clase::Limpia;

  const double tMov = r.low_frac / c.mov_alto;
  const double tLin = r.line_frac / c.linea_alto;
  const double tBb = plano ? std::pow(r.piso_rms / c.rms_piso_max, 2) : 0.0;
  r.indice = std::max({tMov, tLin, tBb});
  r.nivel = r.indice >= c.nivel_alto ? Nivel::Alto : r.indice >= c.nivel_medio ? Nivel::Medio : Nivel::Bajo;
  r.score = (int)std::lround(100 * (1 - std::min(1.0, std::max(0.0, r.indice))));
  if (r.nivel != Nivel::Bajo)
    r.causa = (tMov >= tLin && tMov >= tBb) ? Causa::Movimiento : (tLin >= tBb ? Causa::Linea60 : Causa::BandaAncha);
  return r;
}

// ------------------------------------------- monitor con hilo de análisis
// push() se llama desde el hilo de muestreo (barato: escribe en un buffer circular).
// Cada `paso_s` copia los últimos `ventana_s` y despierta al hilo de análisis.
// tomar() devuelve los resultados nuevos (si hay) sin bloquear el muestreo.
class Monitor {
 public:
  Monitor(int nCanales, const Config& c = Config())
      : c_(c), nch_(nCanales),
        N_((size_t)std::lround(c.ventana_s * c.fs)),
        hop_((size_t)std::lround(c.paso_s * c.fs)),
        ring_(nCanales * N_), snap_(nCanales * N_), local_(nCanales * N_),
        res_(nCanales) {
    th_ = std::thread(&Monitor::bucle, this);
  }
  ~Monitor() {
    { std::lock_guard<std::mutex> l(m_); salir_ = true; }
    cv_.notify_all();
    th_.join();
  }
  Monitor(const Monitor&) = delete;
  Monitor& operator=(const Monitor&) = delete;

  void push(const int* muestra) {
    for (int ch = 0; ch < nch_; ch++) ring_[ch * N_ + w_] = (int16_t)muestra[ch];
    w_ = (w_ + 1) % N_;
    if (llenas_ < N_) llenas_++;
    if (++desde_ < hop_ || llenas_ < N_) return;
    desde_ = 0;
    {
      std::lock_guard<std::mutex> l(m_);
      for (int ch = 0; ch < nch_; ch++)         // desenrolla: más antigua primero
        for (size_t i = 0; i < N_; i++)
          snap_[ch * N_ + i] = ring_[ch * N_ + (w_ + i) % N_];
      pendiente_ = true;
    }
    cv_.notify_one();
  }

  // Vacía el buffer (p. ej. tras reinicializar el Axon).
  void reset() {
    w_ = llenas_ = desde_ = 0;
    std::lock_guard<std::mutex> l(m_);
    pendiente_ = nuevos_ = false;
    gen_++;                                    // descarta un análisis en curso
  }

  bool tomar(std::vector<Resultado>& out) {
    std::lock_guard<std::mutex> l(m_);
    if (!nuevos_) return false;
    out = res_;
    nuevos_ = false;
    return true;
  }

 private:
  void bucle() {
    std::vector<Resultado> r(nch_);
    for (;;) {
      unsigned gen;
      {
        std::unique_lock<std::mutex> l(m_);
        cv_.wait(l, [&] { return pendiente_ || salir_; });
        if (salir_) return;
        std::swap(local_, snap_);
        pendiente_ = false;
        gen = gen_;
      }
      for (int ch = 0; ch < nch_; ch++) r[ch] = evaluar(&local_[ch * N_], N_, c_);
      std::lock_guard<std::mutex> l(m_);
      if (gen != gen_) continue;
      res_ = r;
      nuevos_ = true;
    }
  }

  const Config c_;
  const int nch_;
  const size_t N_, hop_;
  std::vector<int16_t> ring_, snap_, local_;
  size_t w_ = 0, llenas_ = 0, desde_ = 0;    // sólo los toca el hilo de muestreo
  std::vector<Resultado> res_;
  std::mutex m_;
  std::condition_variable cv_;
  bool pendiente_ = false, nuevos_ = false, salir_ = false;
  unsigned gen_ = 0;
  std::thread th_;
};

}  // namespace CalidadEMG
