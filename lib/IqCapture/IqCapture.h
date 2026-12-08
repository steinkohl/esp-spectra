/* =============================================================================
 * IqCapture.h  -  Read raw radio samples ("I/Q samples") from the ESP32-S3
 * =============================================================================
 *
 * WHAT IS THIS?
 * -------------
 * The ESP32-S3 has a built-in 2.4 GHz radio for Wi-Fi and Bluetooth. Normally
 * the radio's output goes straight into a fixed "modem" circuit that only
 * understands Wi-Fi packets. We never get to see the raw signal.
 *
 * In 2026 the ESP-SDR project found a hidden debug feature in the chip. It can
 * copy the raw samples from the radio's analog-to-digital converter (ADC)
 * into normal RAM, where our program can read them. This turns the ESP32-S3
 * into a simple "software defined radio" (SDR) receiver.
 *
 *   antenna -> amplifier -> mixer -> ADC --+--> Wi-Fi modem (normal path)
 *                                          |
 *                                          +--> "dump engine" -> RAM (our path)
 *
 * WHAT ARE I/Q SAMPLES?
 * ---------------------
 * The mixer shifts the radio signal down so that the tuned frequency (the
 * "local oscillator", LO) lands at 0 Hz. Two ADCs then measure the signal:
 *   I = in-phase component, Q = quadrature component (90 degrees shifted).
 * Together, I + jQ is a complex number. With complex samples we can tell
 * frequencies ABOVE the LO apart from frequencies BELOW it. A sample rate of
 * 40 MS/s (mega-samples per second) therefore shows 40 MHz of spectrum,
 * from LO - 20 MHz to LO + 20 MHz.
 *
 * SOURCES
 * -------
 * [1] ESP-SDR, ESPARGOS project, GPL-3.0, commit 3ab3b65 (2026-11-16)
 *     https://github.com/ESPARGOS/esp-sdr
 * [2] ESP-SDR, docs/how-it-works.md, sections "One snapshot, step by step",
 *     "What a captured word looks like" and "Per-chip registers"
 * [3] ESP-SDR, main/targets/esp32s3/receiver.c, function capture() (lines 157-215)
 *     and function s3_tune() (lines 53-65)
 * [4] ESP-SDR, main/common/rx_lo.h, functions rx_lo_plan() and rx_lo_select()
 * [5] ESP-SDR, main/common/rx_gain_force.h, main/common/burst_gain.h and
 *     main/common/rx_gain_verify.c (manual receiver gain)
 *
 * WARNING: All register addresses used here are UNDOCUMENTED. Espressif does
 * not officially support this. It may stop working on other chip revisions.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

namespace iq {

/* Sample rates the dump engine can produce directly in hardware.
 * The numeric values are only our own labels (they match the codes ESP-SDR
 * uses for its "rate" argument, see [3] line 183). */
enum class Rate : uint8_t { MS80 = 0, MS40 = 1, MS16 = 6 };

/* The RAM window for the samples is 64 KiB. Each sample is one 32-bit word,
 * so at most 16384 samples fit. ESP-SDR uses 16380 as its limit [3]. */
constexpr unsigned MAX_SAMPLES = 16380;

/* Extra information about one capture, filled in by capture(). */
struct CaptureInfo {
  uint32_t elapsedUs;  // how long the capture took, in microseconds
  uint8_t gainMin;     // smallest gain index seen during the capture (0..127)
  uint8_t gainMax;     // largest gain index seen during the capture
  bool gainFlag;       // bit 7 of the gain field was set in at least one sample
};

/* ---- Receiver gain ----------------------------------------------------------
 * The receiver amplifies the signal before the ADC. The amount is chosen by a
 * "gain index", a position in the chip's internal gain table (NOT in dB).
 * Higher index = more gain. On the S3 the table has 83 entries, 0..82 [5].
 *
 * By default the automatic gain control (AGC) picks the index by itself. It
 * reacts to the signal, so levels in different segments are not comparable.
 * With a fixed (manual) gain, all segments use the same amplification.
 *
 *   too much gain: strong signals overload the 10-bit ADC ("clipping")
 *   too little gain: weak signals disappear in the ADC's own noise
 */
constexpr int GAIN_AUTO = -1;

// Select a manual gain index (0..maxGainIndex()) or GAIN_AUTO.
// The setting is applied immediately and again after every tuneMHz().
void setGain(int index);
int gain();  // current setting, GAIN_AUTO or the manual index

// Highest calibrated gain index the PHY reports (at most 82).
unsigned maxGainIndex();

/* Switch on the Wi-Fi radio in a receive-only mode.
 * Nothing is ever transmitted. Call once in setup().
 * Returns false if something went wrong (details are printed on Serial). */
bool begin();

/* Tune the receiver to any frequency (in MHz) between MIN_MHZ and MAX_MHZ.
 *
 * How the tuning works (all taken from ESP-SDR, see IqCapture.cpp):
 *  - Wi-Fi channel centers (2412, 2417, ... 2472, 2484 MHz) are tuned with
 *    the PHY library's own channel function.
 *  - Every other frequency first selects channel 1 and then moves the
 *    frequency synthesizer (PLL) to the wanted value with a frequency offset.
 *  - Below 2210 MHz the PLL cannot go directly. The chip has a second divider
 *    in the receive path. We set the PLL to 1.2 x the wanted frequency and
 *    switch on that divider, which divides by 6/5. Result: 1.2 * f * 5/6 = f.
 *
 * After tuning, a manual gain (see setGain) is applied again, because the
 * tuning resets the receiver to the PHY's default gain [5].
 *
 * Outside of about 2400..2500 MHz this is EXPERIMENTAL: the chip was not
 * designed for it, the sensitivity drops and the PLL may not lock.
 * Returns false if the frequency is outside MIN_MHZ..MAX_MHZ. */
constexpr unsigned MIN_MHZ = 1842;  // lowest frequency of the 6/5 divider plan
constexpr unsigned MAX_MHZ = 2651;  // top of the "conservative PLL envelope"
bool tuneMHz(unsigned mhz);

/* Record n samples at the given rate into the RAM window.
 * Example: 8192 samples at 40 MS/s = 8192 / 40e6 s = 205 microseconds.
 * Returns false if the hardware did not finish (timeout). */
bool capture(unsigned n, Rate rate, CaptureInfo *info = nullptr);

/* Pointer to the samples of the last capture.
 * "volatile" tells the compiler that hardware may change this memory,
 * so it must really read it every time. */
const volatile uint32_t *samples();

/* ---- Unpacking one 32-bit sample word -------------------------------------
 * Layout of one word, see [2] "What a captured word looks like":
 *
 *   bit  31..28 |  27  | 26 ..... 20 | 19 ........ 10 | 9 ........... 0
 *       unused  | flag | gain index  |   Q (10 bit)   |   I (10 bit)
 *
 * I and Q are 10-bit "two's complement" numbers (range -512..+511).
 * To turn 10 bits into a normal signed 16-bit number we "sign-extend":
 * shift the 10 bits to the top of a 16-bit value (<< 6), then shift back
 * with an arithmetic shift (>> 6). The arithmetic shift copies the sign bit,
 * so negative numbers stay negative.
 */
static inline int16_t sampleI(uint32_t w) { return (int16_t)((int16_t)((w & 0x3ffu) << 6) >> 6); }
static inline int16_t sampleQ(uint32_t w) { return (int16_t)((int16_t)(((w >> 10) & 0x3ffu) << 6) >> 6); }
// Gain field = bits 20..27. Only bits 20..26 (0..127) hold the index: the S3
// table ends at 82, but values like 207 = 128 + 79 were seen on the board.
// So bit 27 is treated as a separate flag. Its meaning is unknown.
static inline uint8_t sampleGain(uint32_t w) { return (uint8_t)((w >> 20) & 0x7fu); }
static inline bool sampleGainFlag(uint32_t w) { return (w >> 27) & 1u; }

/* Sample rate in samples per second (Hz). */
unsigned rateHz(Rate rate);

}  // namespace iq
