/* =============================================================================
 * Fft.cpp  -  Radix-2 FFT implementation (textbook algorithm, see Fft.h)
 * =============================================================================
 */
#include "Fft.h"

#include <math.h>

/* The constructor computes everything that does not depend on the signal.
 * Doing this once saves a lot of time, because sin() and cos() are slow. */
Fft::Fft(unsigned n) : n_(n), log2n_(0), winSum_(0) {
  if (n_ > MAX_N) n_ = MAX_N;
  while ((1u << log2n_) < n_) log2n_++;  // log2n_ = log2(n)

  // Twiddle factors: the complex numbers e^(-j*2*pi*k/n) used in every stage.
  for (unsigned k = 0; k < n_ / 2; k++) {
    cos_[k] = cosf(2.0f * (float)M_PI * k / n_);
    sin_[k] = -sinf(2.0f * (float)M_PI * k / n_);
  }

  for (unsigned k = 0; k < n_; k++) {
    // Bit reversal: e.g. for n = 8, index 1 = 0b001 becomes 0b100 = 4.
    // The FFT needs its input in this "bit-reversed" order.
    unsigned r = 0;
    for (unsigned b = 0; b < log2n_; b++)
      if (k & (1u << b)) r |= 1u << (log2n_ - 1 - b);
    rev_[k] = (uint16_t)r;

    // Hann window: w(k) = 0.5 - 0.5 * cos(2*pi*k/n)
    win_[k] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * k / n_);
    winSum_ += win_[k];
  }
}

void Fft::transform(float *re, float *im) const {
  // Step 1: reorder the input into bit-reversed order (swap pairs once).
  for (unsigned k = 0; k < n_; k++) {
    unsigned r = rev_[k];
    if (r > k) {
      float t = re[k]; re[k] = re[r]; re[r] = t;
      t = im[k]; im[k] = im[r]; im[r] = t;
    }
  }

  // Step 2: log2(n) stages of "butterflies".
  // Stage 1 combines pairs (len 2), stage 2 groups of 4, ... up to len = n.
  for (unsigned len = 2; len <= n_; len <<= 1) {
    unsigned half = len >> 1;  // distance between the two butterfly inputs
    unsigned step = n_ / len;  // step through the twiddle table
    for (unsigned i = 0; i < n_; i += len) {
      for (unsigned j = 0; j < half; j++) {
        float wr = cos_[j * step], wi = sin_[j * step];
        unsigned a = i + j, b = a + half;
        // Butterfly: t = x[b] * twiddle,  x[a] = x[a] + t,  x[b] = x[a] - t
        float tr = re[b] * wr - im[b] * wi;
        float ti = re[b] * wi + im[b] * wr;
        re[b] = re[a] - tr;
        im[b] = im[a] - ti;
        re[a] += tr;
        im[a] += ti;
      }
    }
  }
}
