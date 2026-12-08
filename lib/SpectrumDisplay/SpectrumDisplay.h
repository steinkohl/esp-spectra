/* =============================================================================
 * SpectrumDisplay.h  -  Draw a spectrum on the 128x64 OLED (SSD1306)
 * =============================================================================
 *
 * Screen layout (y = pixel row, 0 is the top):
 *
 *   y  0..7    header text: peak frequency, peak level, receiver gain
 *              e.g. "2437.3 +38dB G40m"  (m = manual gain, a = AGC,
 *              * = the AGC changed the gain inside one capture)
 *   y  9..54   spectrum: one vertical bar per column, height = level in dB
 *              small dots above the bars = "peak hold" (slowly falling maximum)
 *   y 55       horizontal axis line
 *   y 56       tick marks (every 10, 20, 50 or 100 MHz, depending on the range)
 *   y 57..63   three frequency labels in MHz
 *
 * Each of the 128 columns covers (stop - start) / 128 of frequency,
 * e.g. 2402..2482 MHz -> 0.625 MHz per column.
 *
 * Drawing uses the Adafruit GFX library (drawFastVLine, drawPixel, print...).
 * Nothing is sent to the screen until display() is called at the end.
 */
#pragma once
#include <Adafruit_SSD1306.h>

class SpectrumDisplay {
 public:
  static constexpr int COLS = 128;  // display width in pixels = number of columns

  explicit SpectrumDisplay(Adafruit_SSD1306 &oled) : oled_(oled) {}

  // Frequency of the left and right edge of the plot, in MHz.
  // Changing the range also forgets the noise floor and the peak hold values,
  // because they belong to the old range.
  void setFrequencyRange(float startMHz, float stopMHz) {
    f0_ = startMHz;
    f1_ = stopMHz;
    floorDb_ = NAN;
    resetPeaks();
  }

  // How many dB the plot height represents (e.g. 60 dB over 46 pixels).
  void setSpanDb(float span) { spanDb_ = span; }
  float spanDb() const { return spanDb_; }

  // Peak hold shows the recent maximum of every column as a dot.
  // Short signals (Bluetooth, nRF24) stay visible a bit longer this way.
  void setPeakHold(bool on) { peakHold_ = on; resetPeaks(); }
  bool peakHold() const { return peakHold_; }
  void resetPeaks();

  // Draw one frame. levelDb[] holds one level in dB per column.
  // gainLabel: short text about the receiver gain, e.g. "G40m" (max 6 chars).
  // title: if not nullptr, this text replaces the normal header line
  // (used to show the new range or gain after a button press).
  void draw(const float *levelDb, const char *gainLabel, const char *title = nullptr);

  // Show one or two lines of text, e.g. during startup or after an error.
  void message(const char *line1, const char *line2 = nullptr);

 private:
  int levelToY(float db) const;  // dB value -> pixel row
  // column -> frequency of the column center, and the reverse
  float columnToMHz(int col) const { return f0_ + (f1_ - f0_) * (col + 0.5f) / COLS; }
  int mhzToColumn(float mhz) const { return (int)((mhz - f0_) / (f1_ - f0_) * COLS); }

  Adafruit_SSD1306 &oled_;
  float f0_ = 2402.0f, f1_ = 2482.0f;  // frequency range in MHz
  float spanDb_ = 60.0f;               // dB range of the plot
  float floorDb_ = NAN;                // estimated noise floor = bottom of the plot
  bool peakHold_ = true;
  float peak_[COLS];                   // peak hold value per column in dB
};
