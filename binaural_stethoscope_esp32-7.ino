/*
  BMI-Based Binaural Stethoscope - ESP32 Firmware
  -------------------------------------------------
  Reads two INMP441 MEMS microphones simultaneously over I2S
  (one mic = "left" channel, one mic = "right" channel),
  cleans the signal (DC offset removal + simple bandpass),
  and streams both channels over Serial so you can view them
  live in the Arduino Serial Plotter.

  WIRING (both mics share SD, WS, SCK - only L/R pin differs):

  INMP441 MIC 1 (Right channel / chest position B)
    VDD -> 3.3V
    GND -> GND
    L/R -> GND          <-- makes this mic the RIGHT channel
    WS  -> GPIO 15
    SCK -> GPIO 14
    SD  -> GPIO 32

  INMP441 MIC 2 (Left channel / chest position A)
    VDD -> 3.3V
    GND -> GND
    L/R -> 3.3V          <-- makes this mic the LEFT channel
    WS  -> GPIO 15  (same as MIC1)
    SCK -> GPIO 14  (same as MIC1)
    SD  -> GPIO 32  (same as MIC1)

  IMPORTANT:
  - Add a 100nF ceramic capacitor across VDD-GND at EACH mic,
    as close to the mic pins as possible, to kill power-supply noise.
  - Keep the SD/WS/SCK wires short and away from the ESP32's
    Wi-Fi antenna area to avoid EMI pickup.
  - Use the Arduino IDE Serial Plotter (Tools > Serial Plotter)
    at 115200 baud to see the live waveform.

  HOW TO TEST:
  1. Upload this sketch.
  2. Open Serial Plotter at 115200 baud.
  3. Tap gently near each mic - you should see that channel's
     line spike while the other stays flatter.
*/

#include <driver/i2s.h>

// ---------------- CONFIGURATION ----------------
#define I2S_WS_PIN     15   // Word Select (shared by both mics)
#define I2S_SCK_PIN    14   // Bit Clock   (shared by both mics)
#define I2S_SD_PIN     32   // Serial Data (shared by both mics)

#define I2S_PORT       I2S_NUM_0
#define SAMPLE_RATE    16000        // 16kHz is plenty for heart sounds (~20-800Hz)
#define BUFFER_LEN     256          // number of stereo samples per read

// Set to 1 to enable the simple software bandpass filter (20-400Hz-ish)
#define ENABLE_FILTER  1

// ---------------- GLOBALS ----------------
int32_t rawBuffer[BUFFER_LEN * 2];  // interleaved L,R,L,R... (32-bit slots)

// DC offset trackers (one per channel, slow-moving average)
float dcOffsetLeft  = 0.0f;
float dcOffsetRight = 0.0f;
const float DC_ALPHA = 0.0005f;     // smaller = slower/more stable DC tracking

// Simple 1-pole high-pass state (removes rumble/DC drift, ~ >20Hz)
float hpPrevInLeft = 0, hpPrevOutLeft = 0;
float hpPrevInRight = 0, hpPrevOutRight = 0;
const float HP_ALPHA = 0.995f;      // closer to 1 = lower cutoff

// Simple moving-average low-pass (removes hiss, keeps <~400Hz)
const int LP_WINDOW = 4;
float lpBufLeft[LP_WINDOW]  = {0};
float lpBufRight[LP_WINDOW] = {0};
int lpIndexLeft = 0, lpIndexRight = 0;

// ---------------- I2S SETUP ----------------
void setupI2S() {
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,   // stereo: both mics
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = BUFFER_LEN,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK_PIN,
    .ws_io_num = I2S_WS_PIN,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD_PIN
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);
}

// ---------------- FILTER HELPERS ----------------

// Removes slow-moving DC bias
float removeDC(float sample, float &dcOffset) {
  dcOffset = DC_ALPHA * sample + (1.0f - DC_ALPHA) * dcOffset;
  return sample - dcOffset;
}

// 1-pole high-pass filter: y[n] = alpha * (y[n-1] + x[n] - x[n-1])
float highPass(float sample, float &prevIn, float &prevOut) {
  float out = HP_ALPHA * (prevOut + sample - prevIn);
  prevIn = sample;
  prevOut = out;
  return out;
}

// Simple moving-average low-pass filter
float lowPass(float sample, float *buf, int &idx) {
  buf[idx] = sample;
  idx = (idx + 1) % LP_WINDOW;
  float sum = 0;
  for (int i = 0; i < LP_WINDOW; i++) sum += buf[i];
  return sum / LP_WINDOW;
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  setupI2S();
  Serial.println("Left,Right");   // header line for Serial Plotter legend
}

// ---------------- MAIN LOOP ----------------
void loop() {
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawBuffer, sizeof(rawBuffer), &bytesRead, portMAX_DELAY);

  int samplesRead = bytesRead / sizeof(int32_t); // total L+R slots read

  for (int i = 0; i < samplesRead; i += 2) {
    // INMP441 gives 24-bit data left-justified in a 32-bit frame -> shift down
    int32_t rawLeft  = rawBuffer[i]     >> 8;
    int32_t rawRight = rawBuffer[i + 1] >> 8;

    float left  = (float)rawLeft;
    float right = (float)rawRight;

    // Step 1: remove DC offset
    left  = removeDC(left, dcOffsetLeft);
    right = removeDC(right, dcOffsetRight);

    #if ENABLE_FILTER
      // Step 2: high-pass (kill rumble/drift below ~20Hz)
      left  = highPass(left, hpPrevInLeft, hpPrevOutLeft);
      right = highPass(right, hpPrevInRight, hpPrevOutRight);

      // Step 3: low-pass (smooth out high-frequency hiss)
      left  = lowPass(left, lpBufLeft, lpIndexLeft);
      right = lowPass(right, lpBufRight, lpIndexRight);
    #endif

    // Print as two comma-separated values -> Serial Plotter draws 2 lines
    Serial.print(left, 1);
    Serial.print(",");
    Serial.println(right, 1);
  }
}
