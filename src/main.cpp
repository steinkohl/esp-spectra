/* =============================================================================
 * main.cpp  -  Spectrum monitor (1.85 .. 2.65 GHz) for the CADSE board
 * =============================================================================
 *
 * WHAT DOES THIS PROGRAM DO?
 * --------------------------
 * It shows which frequencies are in use, like a very simple spectrum
 * analyzer. Wi-Fi, Bluetooth, microwave ovens and other 2.4 GHz devices all
 * show up as bars on the OLED. With the bumper buttons you can switch between
 * several frequency ranges (see RANGES below).
 *
 * HOW DOES IT WORK? (one display frame)
 * -------------------------------------
 * The receiver sees 40 MHz at a time, but a range is wider. So we tune to
 * several "segments" one after another and glue them together. Each segment
 * is 20 MHz wide. Example for the Wi-Fi range 2402..2482 MHz:
 *
 *   segment 0: tuned to 2412 MHz, we keep 2402..2422 MHz
 *   segment 1: tuned to 2432 MHz, we keep 2422..2442 MHz
 *   segment 2: tuned to 2452 MHz, we keep 2442..2462 MHz
 *   segment 3: tuned to 2472 MHz, we keep 2462..2482 MHz
 *
 * For each segment:
 *   1. tune the receiver                         (IqCapture: tuneMHz)
 *   2. record 8192 raw I/Q samples at 40 MS/s     (IqCapture: capture)
 *   3. cut them into 32 blocks of 256 samples, multiply each block with a
 *      Hann window, compute its FFT and average the 32 power spectra.
 *      This is Bartlett's averaging with a window, a special case of the
 *      Welch method without overlap. It makes the noise floor smooth.
 *   4. keep only the inner 20 MHz (128 FFT bins), because the receiver's
 *      filter weakens the signal near the edges
 * Then: (segments x 128 bins) -> 128 display columns.
 * Every range has exactly "segments" bins per column, so each column simply
 * shows the strongest of its bins.
 *
 * SOURCES
 * -------
 * The I/Q capture and the tuning (lib/IqCapture) are based on ESP-SDR:
 *   https://github.com/ESPARGOS/esp-sdr (GPL-3.0), commit 3ab3b65
 * Everything in this file (segments, averaging, display mapping, ranges,
 * buttons) is our own code, based on these textbook methods:
 *   M. S. Bartlett, "Smoothing periodograms from time-series with continuous
 *     spectra", Nature 161, pp. 686-687, 1948.  (averaging of blocks)
 *   P. D. Welch, "The use of fast Fourier transform for the estimation of
 *     power spectra: A method based on time averaging over short, modified
 *     periodograms", IEEE Trans. Audio Electroacoust. AU-15(2), pp. 70-73,
 *     1967.  (windowed blocks, Welch also recommends 50 % overlap)
 *   F. J. Harris, "On the use of windows for harmonic analysis with the
 *     discrete Fourier transform", Proc. IEEE 66(1), pp. 51-83, 1978.
 *   C. Rauscher, "Fundamentals of Spectrum Analysis", Rohde & Schwarz, 2001.
 *     (stepped FFT analysis, positive-peak detector)
 *
 * CONTROLS
 * --------
 *   Left bumper   previous frequency range
 *   Right bumper  next frequency range
 *   Touch X       peak hold on/off
 *   Touch Up      smaller dB span (zoom in on levels)
 *   Touch Down    larger dB span
 *   Touch Left    less receiver gain   (AUTO <- 0 <- 10 <- ... <- 80)
 *   Touch Right   more receiver gain   (AUTO -> 0 -> 10 -> ... -> 80)
 *
 * RECEIVER GAIN
 * -------------
 * AUTO lets the chip's automatic gain control (AGC) choose. A manual gain
 * index keeps the amplification the same in all segments, so levels can be
 * compared across the whole range. The manual gain is forced again after
 * every retune (see IqCapture.h). The header shows e.g. "G40m" (manual 40)
 * or "G62a" (AGC chose 62), "*" = the AGC changed the gain inside a capture.
 *
 * LIMITATIONS
 * -----------
 * - Levels are relative (dB above the noise floor), not calibrated dBm.
 * - Gain indices are not dB. Use a signal generator to find out how many dB
 *   one step is, if you need that.
 * - Each segment is recorded for only ~0.2 ms per capture, so short bursts
 *   are caught by chance. Peak hold helps to see them.
 * - Ranges outside 2.4..2.5 GHz are EXPERIMENTAL (see RANGES).
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

#include <Fft.h>
#include <IqCapture.h>
#include <SpectrumDisplay.h>

/* -----------------------------------------------------------------------------
 * Board configuration (CADSE board, see cadse_head schematic Rev 1.2)
 * ---------------------------------------------------------------------------*/
constexpr int OLED_SDA = 8;              // I2C data pin of the OLED
constexpr int OLED_SCL = 9;              // I2C clock pin of the OLED
constexpr uint8_t OLED_ADDR = 0x3C;      // I2C address of the SSD1306
constexpr int touchUpPin = 1;            // touch pad pins, same as the
constexpr int touchXPin = 4;             // CADSE project template
constexpr int touchDownPin = 5;
constexpr int touchLeftPin = 2;
constexpr int touchRightPin = 6;
constexpr uint32_t touchThreshold = 60000;  // touchRead() above this = touched

/* Bumper buttons. Careful, the two are wired differently (schematic,
 * block "Bumper Buttons"):
 *   Left  (U2): GPIO16 is connected to +3V3 when pressed -> reads HIGH
 *   Right (U3): GPIO15 is connected to GND  when pressed -> reads LOW
 * There are no resistors on the board, so we use the chip's internal
 * pull-down (left) and pull-up (right) resistors. */
constexpr int BUTTON_LEFT_PIN = 16;
constexpr int BUTTON_RIGHT_PIN = 15;
constexpr uint32_t DEBOUNCE_MS = 200;   // ignore contact bounce for this long

/* -----------------------------------------------------------------------------
 * Frequency ranges, selected with the bumper buttons
 * ---------------------------------------------------------------------------
 * Each range starts at startMHz and consists of "segments" pieces of 20 MHz.
 * The receiver is tuned to the middle of each piece (start + 10 + 20 * i).
 *
 * Only the first range uses normal Wi-Fi frequencies. All others need the
 * private PLL tuning from ESP-SDR and are EXPERIMENTAL:
 *  - 2210..2651 MHz is the "conservative PLL envelope" named by ESP-SDR
 *    (main/common/rx_lo.h, line 7). The antenna, filters and amplifiers of
 *    the board are made for 2.4..2.5 GHz, so expect lower sensitivity.
 *  - Below 2210 MHz the 6/5 divider trick is used (see IqCapture.h).
 * Check every range with a signal generator before trusting it.
 */
struct Range {
  const char *name;   // shown in the header for a moment after switching
  uint16_t startMHz;  // left edge of the plot
  uint8_t segments;   // number of 20 MHz pieces (= bins per display column)
};
const Range RANGES[] = {
    {"2402-2482 WiFi/BLE", 2402, 4},   // Wi-Fi channels 1..13, Bluetooth, nRF24
    {"2320-2400 exp.", 2320, 4},       // amateur radio 13 cm band (lower part)
    {"2480-2560 exp.", 2480, 4},       // above the ISM band (Wi-Fi ch 14 at 2484)
    {"2560-2640 exp.", 2560, 4},       // LTE band 7 / band 38 area
    {"2210-2650 overview", 2210, 22},  // whole direct PLL range, 3.4 MHz/column
    {"1850-2210 exp. 6/5", 1850, 18},  // 6/5 divider plan, 2.8 MHz/column
};
constexpr unsigned RANGE_COUNT = sizeof(RANGES) / sizeof(RANGES[0]);
constexpr unsigned MAX_SEGMENTS = 22;  // largest "segments" value in RANGES
constexpr uint32_t TITLE_MS = 1500;    // show the range name this long

/* -----------------------------------------------------------------------------
 * Signal processing settings
 * ---------------------------------------------------------------------------*/
constexpr iq::Rate RATE = iq::Rate::MS40;     // 40 MS/s -> 40 MHz visible per capture
constexpr unsigned NFFT = 256;                // FFT size -> bin width 40 MHz / 256 = 156.25 kHz
constexpr unsigned FFTS_PER_CAPTURE = 32;     // 32 x 256 = 8192 samples = 205 us per capture
constexpr unsigned KEEP_BINS = 128;           // keep 128 bins = 20 MHz around the center

/* Measured with a signal generator on the CADSE board: a CW tone 2 MHz BELOW
 * the tuned frequency appeared 2 MHz ABOVE it. The receiver delivers I and Q
 * with the opposite sign convention, so the spectrum must be flipped.
 * (Verified for the Wi-Fi range only. Check the other ranges too!) */
constexpr bool SPECTRUM_INVERTED = true;

const float SPAN_STEPS[] = {40.0f, 60.0f, 80.0f};  // selectable dB spans

/* Gain steps for the Touch Left/Right pads. iq::GAIN_AUTO = AGC.
 * Values above iq::maxGainIndex() are limited by iq::setGain(). */
const int GAIN_STEPS[] = {iq::GAIN_AUTO, 0, 10, 20, 30, 40, 50, 60, 70, 80};
constexpr unsigned GAIN_STEP_COUNT = sizeof(GAIN_STEPS) / sizeof(GAIN_STEPS[0]);

/* -----------------------------------------------------------------------------
 * Global objects and buffers
 * ---------------------------------------------------------------------------*/
Adafruit_SSD1306 oled(128, 64, &Wire, -1);  // -1 = no reset pin
SpectrumDisplay view(oled);
Fft fft(NFFT);

static float re[NFFT], im[NFFT];   // FFT input/output (real and imaginary part)
static float acc[NFFT];            // averaged power per FFT bin
static float bins[MAX_SEGMENTS * KEEP_BINS];    // all kept bins of the current range
static float columnsDb[SpectrumDisplay::COLS];  // 128 display columns in dB
static unsigned spanIndex = 1;     // index into SPAN_STEPS, start with 60 dB
static unsigned rangeIndex = 0;    // index into RANGES
static unsigned gainStep = 0;      // index into GAIN_STEPS, start with AUTO
static char titleText[22];         // header text shown after a button press
static uint32_t titleSetAt = 0;    // millis() when titleText was set

// Diagnostics for the serial log: strongest raw FFT bin per segment
// (offset from the tuned frequency, BEFORE the spectrum is flipped)
static float segPeakMHz[MAX_SEGMENTS], segPeakDb[MAX_SEGMENTS];

/* -----------------------------------------------------------------------------
 * Bumper buttons with interrupts
 * ---------------------------------------------------------------------------
 * A whole frame of a wide range takes over 100 ms. If we only checked the
 * buttons once per frame, short presses could be missed. An interrupt
 * routine ("ISR") runs immediately when the pin changes, wherever the program
 * is at that moment. It only notes the press, the main loop handles it.
 * "volatile" is required for variables that an ISR changes.
 * IRAM_ATTR puts the ISR into fast internal RAM, as the ESP32 requires. */
static volatile int pendingRangeStep = 0;  // -1 = previous, +1 = next
static volatile uint32_t lastButtonMs = 0;

static void IRAM_ATTR onLeftButton() {
  uint32_t now = millis();
  if (now - lastButtonMs > DEBOUNCE_MS) {  // ignore bouncing contacts
    lastButtonMs = now;
    pendingRangeStep = -1;
  }
}

static void IRAM_ATTR onRightButton() {
  uint32_t now = millis();
  if (now - lastButtonMs > DEBOUNCE_MS) {
    lastButtonMs = now;
    pendingRangeStep = +1;
  }
}

/* Switch to another range (wraps around at both ends). */
/* Show a short text in the header for TITLE_MS milliseconds. */
static void showTitle(const char *text) {
  snprintf(titleText, sizeof(titleText), "%s", text);
  titleSetAt = millis();
}

static void selectRange(unsigned index) {
  rangeIndex = index % RANGE_COUNT;
  const Range &r = RANGES[rangeIndex];
  view.setFrequencyRange(r.startMHz, r.startMHz + 20.0f * r.segments);
  showTitle(r.name);
  Serial.printf("Range %u: %s\n", rangeIndex, r.name);
}

/* Select a gain step. The gain is forced again after every retune anyway,
 * so the new setting is active from the next segment on. */
static void selectGainStep(unsigned step) {
  gainStep = step;
  iq::setGain(GAIN_STEPS[gainStep]);
  char text[22];
  if (iq::gain() == iq::GAIN_AUTO)
    snprintf(text, sizeof(text), "Gain AUTO (AGC)");
  else
    snprintf(text, sizeof(text), "Gain manual %d", iq::gain());
  showTitle(text);
  view.setFrequencyRange(RANGES[rangeIndex].startMHz,
                         RANGES[rangeIndex].startMHz + 20.0f * RANGES[rangeIndex].segments);  // new noise floor
  Serial.println(text);
}

/* -----------------------------------------------------------------------------
 * powerSpectrum(): turn the last capture into an averaged power spectrum
 * Result: acc[k] = power in FFT bin k, 1.0 = full-scale sine wave (0 dBFS)
 * ---------------------------------------------------------------------------*/
static void powerSpectrum() {
  const volatile uint32_t *s = iq::samples();
  const unsigned n = NFFT * FFTS_PER_CAPTURE;

  /* Remove the DC offset. The receiver adds a small constant value to I and Q.
   * In the spectrum this would be a large false peak at 0 Hz offset.
   * Subtracting the average of all samples removes it. */
  int32_t si = 0, sq = 0;
  for (unsigned k = 0; k < n; k++) {
    uint32_t w = s[k];
    si += iq::sampleI(w);
    sq += iq::sampleQ(w);
  }
  const float mi = (float)si / n, mq = (float)sq / n;

  /* Averaging (Bartlett/Welch): FFT of each windowed block, add up the
   * power |X|^2 = re^2 + im^2. With 32 blocks the random spread of the noise
   * floor drops by 1/sqrt(32), from about +-5.6 dB to about +-0.75 dB. */
  for (unsigned k = 0; k < NFFT; k++) acc[k] = 0;
  for (unsigned f = 0; f < FFTS_PER_CAPTURE; f++) {
    for (unsigned k = 0; k < NFFT; k++) {
      uint32_t w = s[f * NFFT + k];
      float wk = fft.window(k);  // Hann window, see Fft.h
      re[k] = (iq::sampleI(w) - mi) * wk;
      im[k] = (iq::sampleQ(w) - mq) * wk;
    }
    fft.transform(re, im);
    for (unsigned k = 0; k < NFFT; k++) acc[k] += re[k] * re[k] + im[k] * im[k];
  }

  /* Scaling: divide by the number of blocks (average), and by
   * (window sum * 512)^2 so that a full-scale tone gives exactly 1.0.
   * 512 is the largest amplitude of a 10-bit sample. */
  const float ws = fft.windowSum() * 512.0f;
  const float norm = 1.0f / (FFTS_PER_CAPTURE * ws * ws);
  for (unsigned k = 0; k < NFFT; k++) acc[k] *= norm;
}

/* -----------------------------------------------------------------------------
 * storeSegment(): copy the inner 128 bins of acc[] into bins[]
 * first = true: overwrite, false: keep the maximum of old and new value
 * ---------------------------------------------------------------------------*/
static void storeSegment(unsigned seg, bool first) {
  float *dst = &bins[seg * KEEP_BINS];
  for (unsigned j = 0; j < KEEP_BINS; j++) {
    // j = 0..127 should go from -10 MHz to +10 MHz, i.e. bin offsets -64..+63
    int rel = (int)j - (int)KEEP_BINS / 2;
    if (SPECTRUM_INVERTED) rel = -rel;  // flip the spectrum, see SPECTRUM_INVERTED
    // negative offsets are stored at the end of the FFT output (see Fft.h),
    // "(rel + NFFT) % NFFT" turns -1 into 255, -2 into 254, ...
    float p = acc[(rel + NFFT) % NFFT];
    dst[j] = first ? p : fmaxf(dst[j], p);
  }
  /* The receiver leaks a little of its own oscillator into the signal, which
   * shows up as a spike exactly at the center. We replace the three center
   * bins with a straight line between their neighbours. */
  const unsigned c = KEEP_BINS / 2;
  float a = dst[c - 2], b = dst[c + 2];
  for (int d = -1; d <= 1; d++) dst[c + d] = a + (b - a) * (d + 2) / 4.0f;
}

/* -----------------------------------------------------------------------------
 * Touch pads: react only when a pad is newly touched ("rising edge")
 * ---------------------------------------------------------------------------*/
static bool touched(int pin) { return touchRead(pin) > touchThreshold; }

static void handleTouch() {
  static bool lastUp, lastDown, lastX, lastLeft, lastRight;  // "static" = keeps its value between calls
  bool up = touched(touchUpPin), down = touched(touchDownPin), x = touched(touchXPin);
  bool left = touched(touchLeftPin), right = touched(touchRightPin);
  if (up && !lastUp && spanIndex > 0) spanIndex--;  // smaller span = zoom in
  if (down && !lastDown && spanIndex < 2) spanIndex++;
  if (x && !lastX) view.setPeakHold(!view.peakHold());
  if (left && !lastLeft && gainStep > 0) selectGainStep(gainStep - 1);
  if (right && !lastRight && gainStep < GAIN_STEP_COUNT - 1) selectGainStep(gainStep + 1);
  view.setSpanDb(SPAN_STEPS[spanIndex]);
  lastUp = up;
  lastDown = down;
  lastX = x;
  lastLeft = left;
  lastRight = right;
}

/* -----------------------------------------------------------------------------
 * setup(): runs once after reset
 * ---------------------------------------------------------------------------*/
void setup() {
  Serial.begin(115200);
  delay(1000);  // give the USB serial connection time to come up
  Serial.println("Starting spectrum monitor ...");

  // OLED on I2C, 400 kHz "fast mode" so a full frame takes only ~25 ms
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);
  if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("SSD1306 not found");
  }
  view.setSpanDb(SPAN_STEPS[spanIndex]);
  view.message("Spectrum monitor", "starting radio ...");

  // Bumper buttons: left is active HIGH, right is active LOW (see above).
  // So the left one triggers on the RISING edge, the right one on FALLING.
  pinMode(BUTTON_LEFT_PIN, INPUT_PULLDOWN);
  pinMode(BUTTON_RIGHT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_LEFT_PIN), onLeftButton, RISING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_RIGHT_PIN), onRightButton, FALLING);

  // Start the radio in receive-only mode
  if (!iq::begin()) {
    view.message("Radio init failed", "see serial log");
    Serial.println("iq::begin() failed");
    while (true) delay(1000);  // stop here
  }
  selectGainStep(0);  // start with AUTO
  selectRange(0);
  Serial.printf("Highest calibrated gain index: %u\n", iq::maxGainIndex());
  Serial.println("Ready :)");
}

/* -----------------------------------------------------------------------------
 * loop(): one display frame per call
 * ---------------------------------------------------------------------------*/
void loop() {
  static uint32_t lastFrame = millis();
  static unsigned failures = 0;
  uint8_t gMin = 255, gMax = 0;  // gain range over the whole frame (for the log)
  bool gainJump = false;         // AGC changed the gain INSIDE one capture
  bool gainFlag = false;         // bit 7 of the gain field was seen (for the log)

  /* 0. Handle a button press noted by the interrupt routines */
  int step = pendingRangeStep;
  if (step != 0) {
    pendingRangeStep = 0;
    selectRange(rangeIndex + RANGE_COUNT + step);  // + RANGE_COUNT avoids negative numbers
  }
  const Range &range = RANGES[rangeIndex];

  /* Narrow ranges: 2 captures per segment (catches more short bursts).
   * Wide ranges: 1 capture, otherwise the frame rate gets too low. */
  const unsigned capturesPerSegment = range.segments <= 4 ? 2 : 1;

  /* 1. Record and process all segments of the range */
  for (unsigned seg = 0; seg < range.segments; seg++) {
    const unsigned centerMHz = range.startMHz + 10 + 20 * seg;
    iq::tuneMHz(centerMHz);
    for (unsigned c = 0; c < capturesPerSegment; c++) {
      iq::CaptureInfo info;
      if (!iq::capture(NFFT * FFTS_PER_CAPTURE, RATE, &info)) {
        failures++;  // counted and printed on Serial
        continue;
      }
      gMin = min(gMin, info.gainMin);
      gMax = max(gMax, info.gainMax);
      gainJump |= info.gainMin != info.gainMax;  // only a change inside one capture distorts the spectrum
      gainFlag |= info.gainFlag;
      powerSpectrum();
      storeSegment(seg, c == 0);

      // Diagnostics: strongest raw bin (bin 0 = DC is skipped)
      if (c == 0) {
        unsigned best = 1;
        for (unsigned k = 2; k < NFFT; k++)
          if (k != NFFT - 1 && acc[k] > acc[best]) best = k;
        int rel = best < NFFT / 2 ? (int)best : (int)best - (int)NFFT;  // bin -> signed offset
        segPeakMHz[seg] = rel * (iq::rateHz(RATE) / 1e6f) / NFFT;     // offset in MHz
        segPeakDb[seg] = 10.0f * log10f(acc[best] + 1e-12f);
      }
    }
  }

  /* 2. Reduce the bins to 128 columns. Each column shows the strongest of its
   *    bins, so narrow signals are not averaged away. Then convert to dB:
   *    dB = 10 * log10(power). */
  const unsigned per = range.segments * KEEP_BINS / SpectrumDisplay::COLS;
  for (int col = 0; col < SpectrumDisplay::COLS; col++) {
    float m = 1e-12f;  // tiny value instead of 0, because log10(0) is -infinity
    for (unsigned k = 0; k < per; k++) m = fmaxf(m, bins[col * per + k]);
    columnsDb[col] = 10.0f * log10f(m);
  }

  /* 3. Read the touch pads and draw the frame.
   *    For a short time after switching, the header shows the range name. */
  handleTouch();
  uint32_t now = millis();
  float fps = 1000.0f / max<uint32_t>(1, now - lastFrame);  // frames per second
  lastFrame = now;
  const char *title = (now - titleSetAt < TITLE_MS) ? titleText : nullptr;

  // Gain label: manual -> the set index, AUTO -> the highest index the AGC used
  char gainLabel[8];
  if (iq::gain() == iq::GAIN_AUTO)
    snprintf(gainLabel, sizeof(gainLabel), "G%ua%s", gMax, gainJump ? "*" : "");
  else
    snprintf(gainLabel, sizeof(gainLabel), "G%dm%s", iq::gain(), gainJump ? "*" : "");
  view.draw(columnsDb, gainLabel, title);

  /* 4. Status on the serial monitor every 2 seconds */
  static uint32_t lastLog = 0;
  if (now - lastLog > 2000) {
    lastLog = now;
    char setting[8];
    if (iq::gain() == iq::GAIN_AUTO)
      snprintf(setting, sizeof(setting), "AUTO");
    else
      snprintf(setting, sizeof(setting), "%d", iq::gain());
    // "seen" = gain indices found in the samples. With a manual gain they must
    // equal the setting, otherwise the gain did not latch.
    Serial.printf("%s: %.1f fps, gain setting %s, seen %u..%u%s%s, capture failures %u\n", range.name, fps,
                  setting, gMin, gMax,
                  gainJump ? " (changed inside a capture)" : "", gainFlag ? " [flag bit 7 seen]" : "", failures);
    for (unsigned seg = 0; seg < range.segments; seg++)
      Serial.printf("  LO %u MHz: raw peak at %+6.2f MHz offset, %6.1f dBFS\n", range.startMHz + 10 + 20 * seg,
                    segPeakMHz[seg], segPeakDb[seg]);
  }
}
