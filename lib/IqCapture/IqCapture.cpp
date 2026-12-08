/* =============================================================================
 * IqCapture.cpp  -  Implementation of the raw I/Q capture
 * =============================================================================
 * See IqCapture.h for the background. Sources are numbered as there:
 *   [1] https://github.com/ESPARGOS/esp-sdr (GPL-3.0), commit 3ab3b65
 *   [2] ESP-SDR docs/how-it-works.md
 *   [3] ESP-SDR main/targets/esp32s3/receiver.c
 *   [4] ESP-SDR main/common/rx_lo.h
 *   [5] ESP-SDR main/common/rx_gain_force.h, burst_gain.h, rx_gain_verify.c
 */
#include "IqCapture.h"

#include <Arduino.h>
#include <string.h>

#include "esp_event.h"         // event loop, needed by the Wi-Fi driver
#include "esp_heap_caps.h"     // information about free RAM
#include "esp_netif.h"         // network interface layer, needed by the Wi-Fi driver
#include "esp_timer.h"         // microsecond timer for the timeout
#include "esp_wifi.h"          // official Wi-Fi driver API
#include "heap_memory_layout.h"// SOC_RESERVE_MEMORY_REGION macro
#include "nvs_flash.h"         // flash storage, the Wi-Fi driver expects it
#include "soc/soc.h"           // REG_READ / REG_WRITE macros for hardware registers

/* -----------------------------------------------------------------------------
 * Hardware addresses of the "dump engine" (ESP32-S3 only, undocumented)
 * -----------------------------------------------------------------------------
 * A "register" is a special memory address. Writing to it controls hardware,
 * reading from it returns the hardware status. All values below come from
 * ESP-SDR: [2] table "Per-chip registers" (row ESP32-S3) and [3] lines 31-37.
 */
#define IQ_BASE        0x3fcd0000u  // start of the 64 KiB RAM window for samples [3] L36
#define IQ_END         0x3fce0000u  // end of the window (RAM above holds ROM data)
#define IQ_BUFFER      ((volatile uint32_t *)IQ_BASE)
#define SRAM_OWNER_REG 0x600c101cu  // decides who may write a RAM bank: CPU or dump engine [3] L37
#define DUMP_CTRL_REG  0x60033d5cu  // control register of the dump engine [2] step 5
#define DUMP_LANE_REG  0x60033d90u  // selects which internal signal is recorded [3] L178

/* Bits inside DUMP_CTRL_REG, see [2] "One snapshot, step by step", step 5:
 *   bits  0..14  number of samples to record
 *   bit  15      sample rate 40 MS/s instead of 80 MS/s   [3] L183
 *   bit  16      sample rate 16 MS/s                      [3] L183
 *   bit  18      "done" flag, set by the hardware when finished
 *   bit  19      trigger, a 0 -> 1 -> 0 pulse starts the recording
 *   bit  31      enable the dump engine
 */
#define DUMP_RATE_40   (1u << 15)
#define DUMP_RATE_16   (1u << 16)
#define DUMP_DONE      (1u << 18)
#define DUMP_TRIGGER   (1u << 19)
#define DUMP_ENABLE    (1u << 31)

/* Before each capture we fill the buffer with this "magic" pattern.
 * If any word still contains it afterwards, the hardware did not write that
 * word, so the capture is incomplete. Same value as ESP-SDR [3] L169, L209. */
#define FILL_MAGIC     0xa5a0055au

/* -----------------------------------------------------------------------------
 * Reserve the RAM window
 * -----------------------------------------------------------------------------
 * The dump engine writes directly to 0x3fcd0000..0x3fce0000. If our program
 * (or malloc) also used this RAM, the samples would overwrite our variables.
 * This macro from ESP-IDF tells the heap: "never hand out this address range".
 * ESP-SDR does the same in [3] line 34. */
SOC_RESERVE_MEMORY_REGION(IQ_BASE, IQ_END, iq_dump_window);

/* Symbols created by the linker. They mark where the program's static
 * variables (_data_end, _bss_end) and machine code in RAM (_iram_end) end.
 * "weak" means: if a symbol does not exist, its address is simply 0. */
extern "C" {
extern int _bss_end __attribute__((weak));
extern int _data_end __attribute__((weak));
extern int _iram_end __attribute__((weak));
}

namespace iq {

/* Check that no static variable or RAM code lies inside our sample window.
 * ESP-SDR checks this at link time with an extra linker script
 * (main/targets/esp32s3/sram_guard.ld). With Arduino we cannot easily change
 * the linker script, so we check at runtime instead. */
static bool layoutOk() {
  bool ok = true;
  uintptr_t bss = (uintptr_t)&_bss_end, data = (uintptr_t)&_data_end, iram = (uintptr_t)&_iram_end;
  if (bss && bss > IQ_BASE) ok = false;
  if (data && data > IQ_BASE) ok = false;
  // The same RAM is also visible at a second address for code (IRAM).
  // 0x3fcd0000 in data space corresponds to 0x403c0000 in code space.
  if (iram && iram > 0x403c0000u) ok = false;
  Serial.printf("[iq] _data_end=0x%08x _bss_end=0x%08x _iram_end=0x%08x -> %s\n", (unsigned)data,
                (unsigned)bss, (unsigned)iram, ok ? "OK" : "OVERLAPS DUMP WINDOW");
  multi_heap_info_t h;
  heap_caps_get_info(&h, MALLOC_CAP_INTERNAL);
  Serial.printf("[iq] internal heap free: %u bytes\n", (unsigned)h.total_free_bytes);
  return ok;
}

/* Start the Wi-Fi radio in receive-only mode.
 * This is the same start sequence ESP-SDR uses in app_main() [3] L523-531,
 * but written with Arduino-friendly error handling. */
bool begin() {
  if (!layoutOk()) return false;

  // 1. Flash storage. The Wi-Fi driver needs it, even though we store nothing.
  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }

  // 2. Network layer and event loop. If Arduino already created them,
  //    the functions return "invalid state", which is fine.
  esp_netif_init();
  e = esp_event_loop_create_default();
  if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return false;

  // 3. Start the Wi-Fi driver with default settings.
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  if (esp_wifi_init(&cfg) != ESP_OK) return false;
  esp_wifi_set_storage(WIFI_STORAGE_RAM);
  // WIFI_MODE_NULL = neither station nor access point.
  // The radio is on, but it never sends anything.
  esp_wifi_set_mode(WIFI_MODE_NULL);
  if (esp_wifi_start() != ESP_OK) return false;
  esp_wifi_set_ps(WIFI_PS_NONE);  // no power saving, the receiver stays on

  // 4. Allow channels 1..13 (Germany/Europe). The default setting may only
  //    allow 1..11, then tuning to channel 13 would fail.
  wifi_country_t country;
  memset(&country, 0, sizeof(country));
  memcpy(country.cc, "DE", 3);
  country.schan = 1;
  country.nchan = 13;
  country.policy = WIFI_COUNTRY_POLICY_MANUAL;
  esp_wifi_set_country(&country);

  // 5. Promiscuous mode = "listen to everything". This keeps the receiver
  //    running continuously. ESP-SDR does the same [3] L530.
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);  // ESP-SDR starts on channel 1 [3] L531
  return tuneMHz(2412);
}

/* -----------------------------------------------------------------------------
 * Tuning (private PHY functions, taken from ESP-SDR [3] s3_tune() and [4])
 * -----------------------------------------------------------------------------
 * These two functions live in Espressif's closed-source PHY library
 * (libphy.a). There is no header file for them, so we declare them here.
 * "extern C" tells the C++ compiler that they are plain C functions.
 *
 * Why is it safe to call them from Arduino? The machine code of
 * set_chanfreq(), set_rf_freq_offset() and set_rfpll_freq() is byte-for-byte
 * identical in the PHY libraries of ESP-IDF 4.4.7 (Arduino 2.x), 5.5.6
 * (Arduino 3.x) and the version ESP-SDR uses. We checked this by comparing
 * the compiled functions from https://github.com/espressif/esp-phy-lib.
 */
extern "C" void set_chanfreq(unsigned mhz, unsigned unused);
extern "C" void set_rf_freq_offset(unsigned unused, unsigned mhz, int offset_khz);

/* These two are in the chip's ROM (fixed addresses, listed in ESP-IDF's
 * esp32s3.rom.ld). They read and write registers of the analog radio parts
 * over an internal bus. */
extern "C" unsigned rom_chip_i2c_readReg(unsigned block, unsigned host, unsigned reg);
extern "C" void rom_chip_i2c_writeReg(unsigned block, unsigned host, unsigned reg, unsigned value);

/* Switch the 6/5 divider in the receive path on or off.
 * Register block 0x65, host 1, register 0, bit 4 (mask 0x10) [4] L45-62. */
static void loSelectAlternate(bool on) {
  unsigned old = rom_chip_i2c_readReg(0x65, 1, 0);
  unsigned value = (old & ~0x10u) | (on ? 0x10u : 0u);
  if (value != old) rom_chip_i2c_writeReg(0x65, 1, 0, value);
}

/* -----------------------------------------------------------------------------
 * Manual receiver gain (from ESP-SDR [5])
 * -----------------------------------------------------------------------------
 * rom_rx_gain_force(manual, index) is a function in the chip's ROM (fixed
 * address 0x4000642c in ESP-IDF's esp32s3.rom.ld). ESP-SDR uses it for the
 * S3 in rx_gain_verify.c L16-17.
 *   manual = 1: force this gain index
 *   manual = 0: give control back to the automatic gain control (AGC)
 */
extern "C" void rom_rx_gain_force(unsigned manual, unsigned index);

/* AGC register "AGCPWR_CTRL7": bits 8..14 hold the highest calibrated gain
 * index [5] burst_gain.h L3, L18, L31. */
#define GAIN_MAX_REG 0x6001c02cu

static int gainSetting = GAIN_AUTO;

unsigned maxGainIndex() {
  unsigned maximum = (REG_READ(GAIN_MAX_REG) >> 8) & 127u;
  // ESP-SDR only accepts values up to 82 for the S3 [5] burst_gain.h L40.
  // If the register holds nothing useful, we fall back to 82.
  return (maximum >= 1 && maximum <= 82) ? maximum : 82u;
}

static void applyGain() {
  if (gainSetting == GAIN_AUTO) {
    rom_rx_gain_force(0, 0);  // AGC on [5] rx_gain_verify.c L68
    return;
  }
  /* The "force" signal crosses into another clock domain inside the chip.
   * Two quick writes are not a reliable pulse, so ESP-SDR writes "not forced"
   * first, waits 2 us, then writes "forced" and waits again
   * [5] rx_gain_force.h L11-17. We do exactly the same. */
  unsigned index = (unsigned)gainSetting;
  rom_rx_gain_force(0, index);
  delayMicroseconds(2);
  rom_rx_gain_force(1, index);
  delayMicroseconds(2);
}

void setGain(int index) {
  if (index != GAIN_AUTO) {
    if (index < 0) index = 0;
    if ((unsigned)index > maxGainIndex()) index = (int)maxGainIndex();
  }
  gainSetting = index;
  applyGain();
}

int gain() { return gainSetting; }

bool tuneMHz(unsigned mhz) {
  if (mhz < MIN_MHZ || mhz > MAX_MHZ) return false;

  // Frequency plan [4] rx_lo_plan(), L15-18:
  // below 2210 MHz the PLL runs at 1.2 x the wanted frequency.
  bool alternate = mhz >= 1842 && mhz < 2210;
  unsigned khz = mhz * (alternate ? 1200u : 1000u);  // PLL frequency in kHz
  unsigned pllMhz = khz / 1000u;
  int pllOffsetKhz = (int)(khz % 1000u);

  // Is it a Wi-Fi channel center? [3] L61
  bool channel = (mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484;

  // Same order as ESP-SDR [3] L62-64 and L134-135
  loSelectAlternate(false);                     // normal divider while tuning
  set_chanfreq(channel ? mhz : 2412, 0);        // channel tuning (or channel 1 as a base)
  if (!channel) set_rf_freq_offset(0, pllMhz, pllOffsetKhz);  // move the PLL
  if (alternate) loSelectAlternate(true);       // switch on the 6/5 divider

  // Let the PLL and the automatic gain control settle.
  // ESP-SDR waits 3 ms after a full receiver setup [3] L135. For normal
  // tuning 1.5 ms worked in our tests, the divider plan gets the full 3 ms.
  delayMicroseconds(alternate ? 3000 : 1500);

  // Tuning releases a forced gain and selects the PHY's default gain
  // ([3] L139-140). ESP-SDR therefore applies the gain after every receiver
  // setup, after the settling delay ([3] L135-136). We do the same.
  applyGain();
  return true;
}

unsigned rateHz(Rate rate) {
  switch (rate) {
    case Rate::MS40: return 40000000u;
    case Rate::MS16: return 16000000u;
    default: return 80000000u;
  }
}

/* Record one snapshot. This follows ESP-SDR's capture() [3] L157-215 and the
 * step-by-step description in [2]. Comments explain each step. */
bool capture(unsigned n, Rate rate, CaptureInfo *info) {
  if (n == 0 || n > MAX_SAMPLES) n = MAX_SAMPLES;

  // Step 1: fill the buffer with the magic pattern (see FILL_MAGIC above).
  for (unsigned j = 0; j < n; j++) IQ_BUFFER[j] = FILL_MAGIC;

  // Step 2: build the control word: enable + sample rate + number of samples.
  //         Data source 0 (bits 20+) = I/Q samples [2] step 5.
  uint32_t rateBits = rate == Rate::MS40 ? DUMP_RATE_40 : rate == Rate::MS16 ? DUMP_RATE_16 : 0u;
  uint32_t ctrl = DUMP_ENABLE | rateBits | n;

  // Step 3: remember who currently owns the RAM bank, so we can restore it.
  uint32_t owner = REG_READ(SRAM_OWNER_REG);
  int64_t start = esp_timer_get_time();

  // Step 4: stop the engine, then select the four signal "lanes".
  //         Values 0, 1, 2, 3 in the four 6-bit fields select the receiver's
  //         I and Q outputs [2], [3] L178.
  REG_WRITE(DUMP_CTRL_REG, 0);
  REG_WRITE(DUMP_LANE_REG, 0u | (1u << 6) | (2u << 12) | (3u << 18));

  // Step 5: give the RAM bank to the dump engine. Value 4 in the lowest bits
  //         selects the bank at 0x3fcd0000 [3] L180. While the engine owns
  //         the bank, the CPU must NOT read it.
  REG_WRITE(SRAM_OWNER_REG, (owner & ~15u) | 4u);

  // Step 6: start the recording with a trigger pulse (bit 19: 0 -> 1 -> 0).
  REG_WRITE(DUMP_CTRL_REG, ctrl);
  REG_WRITE(DUMP_CTRL_REG, ctrl | DUMP_TRIGGER);
  REG_WRITE(DUMP_CTRL_REG, ctrl);

  // Step 7: wait until the hardware sets the "done" bit, at most 20 ms.
  while (!(REG_READ(DUMP_CTRL_REG) & DUMP_DONE) && esp_timer_get_time() - start < 20000) {
  }
  bool done = (REG_READ(DUMP_CTRL_REG) & DUMP_DONE) != 0;
  uint32_t elapsed = (uint32_t)(esp_timer_get_time() - start);

  // Step 8: stop the engine and give the RAM bank back to the CPU.
  REG_WRITE(DUMP_CTRL_REG, 0);
  REG_WRITE(SRAM_OWNER_REG, owner);
  if (!done) return false;

  // Step 9: check that every word was written, and collect the gain range.
  //         With AGC the gain may change during a capture. Each sample stores
  //         the gain index that was active, so we can detect such changes.
  uint8_t gmin = 255, gmax = 0;
  bool flag = false;
  for (unsigned j = 0; j < n; j++) {
    uint32_t w = IQ_BUFFER[j];
    if (w == FILL_MAGIC) return false;  // incomplete capture
    uint8_t g = sampleGain(w);
    if (g < gmin) gmin = g;
    if (g > gmax) gmax = g;
    flag |= sampleGainFlag(w);
  }
  if (info) {
    info->elapsedUs = elapsed;
    info->gainMin = gmin;
    info->gainMax = gmax;
    info->gainFlag = flag;
  }
  return true;
}

const volatile uint32_t *samples() { return IQ_BUFFER; }

}  // namespace iq
