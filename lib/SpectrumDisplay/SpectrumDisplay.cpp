/* =============================================================================
 * SpectrumDisplay.cpp  -  Drawing code (own design, no external sources)
 * =============================================================================
 */
#include "SpectrumDisplay.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static constexpr int PLOT_TOP = 9;            // first pixel row of the plot
static constexpr int PLOT_BOTTOM = 54;        // last pixel row of the plot
static constexpr int AXIS_Y = 55;             // row of the axis line
static constexpr float PEAK_DECAY_DB = 0.6f;  // peak hold falls by this much per frame

void SpectrumDisplay::resetPeaks() {
  for (int c = 0; c < COLS; c++) peak_[c] = -1e9f;  // "minus infinity"
}

/* Convert a level in dB into a pixel row.
 * The bottom of the plot is the noise floor, the top is floor + span.
 * Screen rows count downwards, so a higher level gives a SMALLER y. */
int SpectrumDisplay::levelToY(float db) const {
  float h = (float)(PLOT_BOTTOM - PLOT_TOP + 1);  // plot height in pixels
  float y = PLOT_BOTTOM + 1 - (db - floorDb_) / spanDb_ * h;
  if (y < PLOT_TOP) y = PLOT_TOP;                 // clip at the top
  if (y > PLOT_BOTTOM + 1) y = PLOT_BOTTOM + 1;   // below the floor: no bar
  return (int)y;
}

// Helper for qsort(): compare two floats
static int cmpFloat(const void *a, const void *b) {
  float x = *(const float *)a, y = *(const float *)b;
  return (x > y) - (x < y);
}

void SpectrumDisplay::draw(const float *levelDb, const char *gainLabel, const char *title) {
  /* --- 1. Estimate the noise floor -------------------------------------------
   * Most columns contain only noise, so we sort all levels and take the value
   * 25 % from the bottom. Strong signals do not influence this value.
   * The estimate changes slowly (5 % per frame), so the plot does not jump. */
  float sorted[COLS];
  memcpy(sorted, levelDb, sizeof(sorted));
  qsort(sorted, COLS, sizeof(float), cmpFloat);
  float nf = sorted[COLS / 4] - 3.0f;  // 3 dB margin so the noise is visible
  floorDb_ = isnan(floorDb_) ? nf : floorDb_ + 0.05f * (nf - floorDb_);

  /* --- 2. Find the strongest column ----------------------------------------- */
  int peakCol = 0;
  for (int c = 1; c < COLS; c++)
    if (levelDb[c] > levelDb[peakCol]) peakCol = c;

  oled_.clearDisplay();
  oled_.setTextColor(SSD1306_WHITE);
  oled_.setTextSize(1);  // 6x8 pixel font, 21 characters per line

  /* --- 3. Header: e.g. "2437.3 +38dB G40m" ----------------------------------
   * frequency of the strongest column, its level above the noise floor and
   * the gain label prepared by main.cpp. */
  char hdr[24];
  if (title) {
    snprintf(hdr, sizeof(hdr), "%s", title);
  } else {
    snprintf(hdr, sizeof(hdr), "%6.1f +%2.0fdB %s", columnToMHz(peakCol), levelDb[peakCol] - floorDb_,
             gainLabel);
  }
  oled_.setCursor(0, 0);
  oled_.print(hdr);

  /* --- 4. Spectrum bars and peak hold dots ---------------------------------- */
  for (int c = 0; c < COLS; c++) {
    int y = levelToY(levelDb[c]);
    // filled bar from the level down to the bottom of the plot
    if (y <= PLOT_BOTTOM) oled_.drawFastVLine(c, y, PLOT_BOTTOM - y + 1, SSD1306_WHITE);
    if (peakHold_) {
      // keep the maximum, but let it fall slowly
      peak_[c] = fmaxf(peak_[c] - PEAK_DECAY_DB, levelDb[c]);
      int py = levelToY(peak_[c]);
      // only draw the dot if it is clearly above the bar
      if (py < y - 1 && py <= PLOT_BOTTOM) oled_.drawPixel(c, py, SSD1306_WHITE);
    }
  }

  /* --- 5. Small triangle above the strongest column ------------------------- */
  int my = levelToY(levelDb[peakCol]) - 2;
  if (my >= PLOT_TOP + 1) oled_.fillTriangle(peakCol - 2, my - 2, peakCol + 2, my - 2, peakCol, my, SSD1306_WHITE);

  /* --- 6. Frequency axis ----------------------------------------------------
   * Choose the smallest tick distance that gives at most 10 ticks:
   * 80 MHz range -> every 10 MHz, 440 MHz range -> every 50 MHz. */
  const float span = f1_ - f0_;
  const int steps[] = {5, 10, 20, 50, 100, 200};
  int tick = steps[5];
  for (int st : steps) {
    if (span / st <= 10) {
      tick = st;
      break;
    }
  }
  oled_.drawFastHLine(0, AXIS_Y, COLS, SSD1306_WHITE);
  for (int f = (int)ceilf(f0_ / tick) * tick; f <= f1_; f += tick) {
    int x = mhzToColumn((float)f);
    if (x >= 0 && x < COLS) oled_.drawPixel(x, AXIS_Y + 1, SSD1306_WHITE);
  }

  /* Three labels near 1/6, 1/2 and 5/6 of the width, rounded to a tick.
   * A 4-digit label is 24 pixels wide, so we center it on its tick. */
  const float pos[] = {1.0f / 6, 0.5f, 5.0f / 6};
  for (float p : pos) {
    int f = (int)lroundf((f0_ + p * span) / tick) * tick;
    int x = mhzToColumn((float)f) - 12;
    if (x < 0) x = 0;
    if (x > COLS - 24) x = COLS - 24;
    oled_.setCursor(x, 57);
    oled_.print(f);
  }

  oled_.display();  // send the finished picture to the OLED over I2C
}

void SpectrumDisplay::message(const char *line1, const char *line2) {
  oled_.clearDisplay();
  oled_.setTextColor(SSD1306_WHITE);
  oled_.setTextSize(1);
  oled_.setCursor(0, 20);
  oled_.print(line1);
  if (line2) {
    oled_.setCursor(0, 32);
    oled_.print(line2);
  }
  oled_.display();
}
