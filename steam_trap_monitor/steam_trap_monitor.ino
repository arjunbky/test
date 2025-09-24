/*
  Steam Trap Vibration Monitor - ESP32-S3

  Description:
  - Non-blocking vibration event detection using peak-to-peak amplitude over a short rolling window
  - On trigger: precise snapshot capture for FFT, Hann windowing, frequency analysis
  - Extracts features: Trigger amplitude, dominant frequency, high-frequency energy percent
  - Logs features only to SD card (SDIO via SD_MMC) as CSV

  Platform: ESP32-S3 (Arduino framework)
  Libraries: SD_MMC.h, arduinoFFT.h

  Notes:
  - Ensure arduinoFFT library is installed from Library Manager
  - Configure ANALOG_PIN and SD_MMC mode according to your board wiring
  - This sketch uses busy-wait microsecond timing for sampling; for very high Fs consider ADC DMA/I2S
*/

#include <Arduino.h>
#include <SD_MMC.h>
#include <arduinoFFT.h>

/* ========================= USER CONFIGURATION ========================= */

// --- Hardware Pins ---
// Piezo/vibration sensor analog input pin
// Set to your ESP32-S3 ADC-capable GPIO, e.g., 1, 2, 4, etc. (Consult your board's pinout)
static const int ANALOG_PIN = 1;

// SD_MMC bus mode
// true = 1-bit mode (more compatible on many ESP32-S3 boards), false = 4-bit mode (faster, requires proper wiring)
static const bool SD_MMC_USE_1BIT_MODE = true;

// Optional: custom SD_MMC mount point
static const char* SD_MOUNT_POINT = "/sdcard";

// CSV file path on SD card
static const char* LOG_FILE_PATH = "/vibration_log.csv";

// --- Event Triggering ---
// Peak-to-peak amplitude threshold in raw ADC counts (0-4095 for 12-bit). Tune to your sensor.
static const uint16_t EVENT_THRESHOLD = 300; // example sensitivity; increase to reduce false triggers

// Debounce time between events in milliseconds (prevents double-counting)
static const uint32_t DEBOUNCE_TIME_MS = 1500;

// Monitoring window length (ms) over which peak-to-peak is computed non-blocking
static const uint32_t MONITOR_WINDOW_MS = 25; // 20-30ms recommended

// Monitoring sample spacing in microseconds (controls how often we read ADC during monitoring)
static const uint32_t MONITOR_SAMPLE_INTERVAL_US = 500; // 2 kHz monitor sampling

// --- FFT Settings ---
// Total samples in snapshot (must be power of two for arduinoFFT)
static const uint16_t FFT_SAMPLES = 1024; // 512/1024/2048 typical; larger = better resolution, more time/memory

// Sampling frequency for snapshot capture (Hz)
static const double SAMPLING_FREQUENCY = 10000.0; // 10 kHz example; ensure analogRead can keep up

// High-frequency energy cutoff (Hz) for the spectral energy metric
static const double HF_CUTOFF_HZ = 2000.0;

// --- ADC Configuration ---
// ADC resolution bits for analogRead (ESP32-S3 supports up to 12)
static const uint8_t ADC_RESOLUTION_BITS = 12;

// ADC attenuation for input range; use ADC_11db for wider range on ESP32-S3
static const adc_attenuation_t ADC_ATTENUATION = ADC_11db;

/* ========================= END USER CONFIGURATION ========================= */

// Derived constants
static const uint16_t ADC_MAX_VALUE = (1U << ADC_RESOLUTION_BITS) - 1U; // e.g., 4095 for 12-bit
static const double   ADC_MID_SCALE = static_cast<double>(ADC_MAX_VALUE) / 2.0; // approximate mid-scale

// FFT buffers (global static to avoid stack pressure)
static double vReal[FFT_SAMPLES];
static double vImag[FFT_SAMPLES];

// FFT object (uses provided arrays)
static arduinoFFT FFT(vReal, vImag, FFT_SAMPLES, SAMPLING_FREQUENCY);

// Monitoring state
static uint32_t monitorWindowStartMs = 0;
static uint32_t lastMonitorSampleUs = 0;
static uint16_t monitorMinSample = 0xFFFF;
static uint16_t monitorMaxSample = 0;
static uint32_t lastEventTimeMs = 0;

// SD state
static bool sdInitialized = false;

// Utility: ensure SD card initialized and CSV header present
static bool ensureSdReadyAndHeader();

// Capture precise ADC samples for FFT
static void captureAdcSnapshot();

// Analyze snapshot using FFT and extract features
struct AnalysisResult {
  bool success;
  double dominantFrequencyHz;
  double highFrequencyEnergyPercent; // 0.0 - 100.0
};

static AnalysisResult analyzeSnapshot();

// Append one CSV row to log file
static bool appendCsvRow(uint32_t timestampMs, uint16_t triggerP2P, double peakHz, double hfEnergyPct);

// Compute percentage of spectral energy above cutoff from magnitude spectrum
static double computeHighFrequencyEnergyPercent(const double* magnitudes, uint16_t bins, double cutoffHz, double binResolutionHz);

// Initialize monitoring state for a new window
static void resetMonitorWindow(uint32_t nowMs) {
  monitorWindowStartMs = nowMs;
  monitorMinSample = 0xFFFF;
  monitorMaxSample = 0;
}

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println(F("Steam Trap Vibration Monitor - ESP32-S3"));

  // Configure ADC
  analogReadResolution(ADC_RESOLUTION_BITS);
  analogSetPinAttenuation(ANALOG_PIN, ADC_ATTENUATION);

  // Initialize SD_MMC
  Serial.print(F("Initializing SD_MMC... "));
  sdInitialized = SD_MMC.begin(SD_MOUNT_POINT, SD_MMC_USE_1BIT_MODE);
  if (!sdInitialized) {
    Serial.println(F("FAILED"));
    Serial.println(F("[ERROR] SD_MMC initialization failed. Check wiring and SD card."));
  } else {
    Serial.println(F("OK"));
    ensureSdReadyAndHeader();
  }

  // Initialize monitoring state
  uint32_t nowMs = millis();
  resetMonitorWindow(nowMs);
  lastMonitorSampleUs = micros();

  // Report configuration
  Serial.print(F("Analog pin: ")); Serial.println(ANALOG_PIN);
  Serial.print(F("Monitor window (ms): ")); Serial.println(MONITOR_WINDOW_MS);
  Serial.print(F("Event threshold (ADC counts p2p): ")); Serial.println(EVENT_THRESHOLD);
  Serial.print(F("Debounce (ms): ")); Serial.println(DEBOUNCE_TIME_MS);
  Serial.print(F("FFT samples: ")); Serial.println(FFT_SAMPLES);
  Serial.print(F("Sampling Freq (Hz): ")); Serial.println(SAMPLING_FREQUENCY, 2);
  Serial.print(F("HF cutoff (Hz): ")); Serial.println(HF_CUTOFF_HZ, 2);
}

void loop() {
  const uint32_t nowMs = millis();
  const uint32_t nowUs = micros();

  // Non-blocking monitor sampling at defined interval
  if ((uint32_t)(nowUs - lastMonitorSampleUs) >= MONITOR_SAMPLE_INTERVAL_US) {
    lastMonitorSampleUs = nowUs;
    uint16_t sample = static_cast<uint16_t>(analogRead(ANALOG_PIN));
    if (sample < monitorMinSample) monitorMinSample = sample;
    if (sample > monitorMaxSample) monitorMaxSample = sample;
  }

  // If monitoring window elapsed, evaluate peak-to-peak
  if ((uint32_t)(nowMs - monitorWindowStartMs) >= MONITOR_WINDOW_MS) {
    const uint16_t p2p = (monitorMaxSample >= monitorMinSample)
                         ? static_cast<uint16_t>(monitorMaxSample - monitorMinSample)
                         : 0;

    // Debounce check
    const bool debounceActive = (uint32_t)(nowMs - lastEventTimeMs) < DEBOUNCE_TIME_MS;

    if (!debounceActive && p2p >= EVENT_THRESHOLD) {
      Serial.print(F("Event trigger: p2p="));
      Serial.print(p2p);
      Serial.println(F(" ADC counts. Starting detailed analysis..."));

      lastEventTimeMs = nowMs;

      // Capture snapshot and analyze
      captureAdcSnapshot();
      AnalysisResult res = analyzeSnapshot();

      if (res.success) {
        Serial.print(F("Dominant Freq: "));
        Serial.print(res.dominantFrequencyHz, 1);
        Serial.print(F(" Hz, HF Energy: "));
        Serial.print(res.highFrequencyEnergyPercent, 1);
        Serial.println(F(" %"));

        if (sdInitialized || ensureSdReadyAndHeader()) {
          const bool ok = appendCsvRow(nowMs, p2p, res.dominantFrequencyHz, res.highFrequencyEnergyPercent);
          if (ok) {
            Serial.println(F("[SD] Event logged."));
          } else {
            Serial.println(F("[ERROR] Failed to append to CSV."));
          }
        }
      } else {
        Serial.println(F("[ERROR] Analysis failed."));
      }
    }

    // Reset for next monitoring window
    resetMonitorWindow(nowMs);
  }
}

static bool ensureSdReadyAndHeader() {
  if (!sdInitialized) {
    sdInitialized = SD_MMC.begin(SD_MOUNT_POINT, SD_MMC_USE_1BIT_MODE);
    if (!sdInitialized) {
      Serial.println(F("[ERROR] SD_MMC not initialized."));
      return false;
    }
  }

  // Create file with header if missing
  if (!SD_MMC.exists(LOG_FILE_PATH)) {
    File f = SD_MMC.open(LOG_FILE_PATH, FILE_WRITE);
    if (!f) {
      Serial.println(F("[ERROR] Could not create log file."));
      return false;
    }
    f.println(F("Timestamp,Amplitude,PeakFreq_Hz,HighFreqEnergy_Percent"));
    f.flush();
    f.close();
    Serial.println(F("[SD] Created log file with header."));
  }
  return true;
}

static bool appendCsvRow(uint32_t timestampMs, uint16_t triggerP2P, double peakHz, double hfEnergyPct) {
  if (!sdInitialized && !ensureSdReadyAndHeader()) {
    return false;
  }
  File f = SD_MMC.open(LOG_FILE_PATH, FILE_APPEND);
  if (!f) {
    Serial.println(F("[ERROR] Could not open log file for append."));
    return false;
  }

  // Format: Timestamp,Amplitude,PeakFreq_Hz,HighFreqEnergy_Percent
  f.print(timestampMs);
  f.print(',');
  f.print(triggerP2P);
  f.print(',');
  f.print(peakHz, 2);
  f.print(',');
  f.println(hfEnergyPct, 2);
  f.flush();
  f.close();
  return true;
}

static void captureAdcSnapshot() {
  // Precise fixed-rate sampling using micros()-based timing
  const uint32_t samplePeriodUs = static_cast<uint32_t>(1000000.0 / SAMPLING_FREQUENCY);
  uint32_t nextSampleTime = micros();

  // Capture raw ADC samples into vReal, set vImag to 0
  for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
    // Busy-wait until target time
    const uint32_t nowUs = micros();
    if ((uint32_t)(nowUs - nextSampleTime) < samplePeriodUs) {
      // wait until nextSampleTime
      while ((uint32_t)(micros() - nextSampleTime) < samplePeriodUs) {
        // tight spin; consider light yield to RTOS if needed
      }
      nextSampleTime += samplePeriodUs;
    } else {
      // We are late; reschedule from current time to avoid drift accumulation
      nextSampleTime = nowUs + samplePeriodUs;
    }

    uint16_t raw = static_cast<uint16_t>(analogRead(ANALOG_PIN));
    vReal[i] = static_cast<double>(raw);
    vImag[i] = 0.0;
  }
}

static AnalysisResult analyzeSnapshot() {
  AnalysisResult result{false, 0.0, 0.0};

  // Remove DC offset by subtracting mean
  double mean = 0.0;
  for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
    mean += vReal[i];
  }
  mean /= static_cast<double>(FFT_SAMPLES);
  for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
    vReal[i] -= mean;
  }

  // Apply Hann window to reduce spectral leakage
  FFT.Windowing(FFT_WIN_TYP_HANN, FFT_FORWARD);

  // Compute FFT
  FFT.Compute(FFT_FORWARD);

  // Convert complex to magnitude
  FFT.ComplexToMagnitude();

  // FFT output magnitudes for bins 0..N/2 are valid for real-input FFT
  const uint16_t numBins = FFT_SAMPLES / 2;
  const double binResolutionHz = SAMPLING_FREQUENCY / static_cast<double>(FFT_SAMPLES);

  // Find dominant frequency (exclude DC bin 0)
  uint16_t peakIndex = 1; // start at bin 1
  double peakMagnitude = vReal[1];
  for (uint16_t i = 2; i < numBins; i++) {
    if (vReal[i] > peakMagnitude) {
      peakMagnitude = vReal[i];
      peakIndex = i;
    }
  }
  const double dominantFreqHz = static_cast<double>(peakIndex) * binResolutionHz;

  // Compute high-frequency energy percentage
  const double hfPct = computeHighFrequencyEnergyPercent(vReal, numBins, HF_CUTOFF_HZ, binResolutionHz);

  // Populate result
  result.success = true;
  result.dominantFrequencyHz = dominantFreqHz;
  result.highFrequencyEnergyPercent = hfPct;

  return result;
}

static double computeHighFrequencyEnergyPercent(const double* magnitudes, uint16_t bins, double cutoffHz, double binResolutionHz) {
  // bins corresponds to N/2; magnitudes[0..bins-1]
  if (bins == 0) return 0.0;
  const uint16_t cutoffIndex = (cutoffHz <= 0.0) ? 0 : (uint16_t)ceil(cutoffHz / binResolutionHz);

  double totalEnergy = 0.0;
  double hfEnergy = 0.0;

  // Start from bin 1 to skip DC
  for (uint16_t i = 1; i < bins; i++) {
    const double mag = magnitudes[i];
    const double e = mag * mag; // energy ~ magnitude^2
    totalEnergy += e;
    if (i >= cutoffIndex) {
      hfEnergy += e;
    }
  }

  if (totalEnergy <= 0.0) return 0.0;
  double pct = (hfEnergy / totalEnergy) * 100.0;
  if (pct < 0.0) pct = 0.0;
  if (pct > 100.0) pct = 100.0;
  return pct;
}

