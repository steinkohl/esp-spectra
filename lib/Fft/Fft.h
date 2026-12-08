/* =============================================================================
 * Fft.h  -  A small Fast Fourier Transform (FFT)
 * =============================================================================
 *
 * WHAT DOES AN FFT DO?
 * --------------------
 * A radio signal recorded over time is a list of samples. The FFT converts
 * this list into a list of "frequency bins". Each bin tells how much signal
 * energy is at one frequency. This is exactly what a spectrum analyzer shows.
 *
 * With N samples taken at sample rate fs, the FFT returns N bins, each
 * fs / N wide. Example: N = 256, fs = 40 MS/s -> each bin is 156.25 kHz wide.
 *
 * For complex (I/Q) input, the bins are ordered like this:
 *   bin 0           = 0 Hz offset (exactly at the tuned frequency)
 *   bin 1 .. N/2-1  = positive offsets (above the tuned frequency)
 *   bin N/2 .. N-1  = negative offsets (below the tuned frequency)
 *
 * WINDOW FUNCTION
 * ---------------
 * The FFT assumes the signal repeats forever. Our snapshot starts and ends
 * abruptly, which smears a single tone over many bins ("spectral leakage").
 * Multiplying the samples with a smooth "Hann window" (0 at the edges, 1 in
 * the middle) reduces this smearing a lot.
 *
 * The algorithm is the classic iterative radix-2 Cooley-Tukey FFT, as found
 * in any signal processing textbook (e.g. Oppenheim & Schafer, "Discrete-Time
 * Signal Processing", chapter 9). It does not use code from ESP-SDR.
 */
#pragma once
#include <stdint.h>

class Fft {
 public:
  // Largest supported FFT size. n must be a power of two (64, 128, 256, ...).
  static constexpr unsigned MAX_N = 1024;

  // Precompute all tables for an FFT of size n.
  explicit Fft(unsigned n);

  // Transform in place: re[] and im[] hold the input (I and Q) and are
  // overwritten with the result (real and imaginary part of each bin).
  void transform(float *re, float *im) const;

  unsigned size() const { return n_; }

  // Hann window value for sample k (between 0 and 1).
  float window(unsigned k) const { return win_[k]; }

  // Sum of all window values. Needed to scale the result so that a
  // full-scale sine wave reads 0 dB, no matter which window is used.
  float windowSum() const { return winSum_; }

 private:
  unsigned n_;              // FFT size
  unsigned log2n_;          // number of FFT stages, n = 2^log2n
  float cos_[MAX_N / 2];    // precomputed "twiddle factors" cos(2*pi*k/n)
  float sin_[MAX_N / 2];    // and -sin(2*pi*k/n)
  float win_[MAX_N];        // Hann window
  float winSum_;            // sum of the window values
  uint16_t rev_[MAX_N];     // bit-reversed index table for reordering
};
