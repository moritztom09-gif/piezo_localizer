/*
  AD7606 + RP2350 (Waveshare RP2350 Zero Mini) high-rate burst acquisition.

  Default mode: 100 kSPS, triggered burst capture.
    - PIO0 generates CONVST/CS/SCLK and reads V1..V4 on DOUTA at exactly
      100 kSPS (fixed 1500-cycle period at 150 MHz PIO clock).
    - DMA streams the PIO RX FIFO into a 32 KB RAM ring buffer.
    - The CPU runs a 3 mV high-pass trigger on the latest samples.
    - On a trigger it captures 6 ms pre + 30 ms post and sends ONE binary
      packet over USB serial:
            "AD76" + uint32 firstSample + uint16 count + count * 4 int16
      with count = PRE_SAMPLES + POST_SAMPLES = 3600.
    - The trigger sample is at index PRE_SAMPLES in the packet window.

  This protocol matches piezo_localizer.py, piezo_calibrate_speed.py and
  ad7606_plot.py at 100 kSPS burst mode. Keep the timing/window constants in
  sync between this file and piezo_localizer.py. The trigger threshold can be
  changed over USB serial with "TRIG:<mV>\n" and resets to 3 mV on restart.
  Sending "TRIG:<mV>\n" also selects triggered-burst mode. Sending
  "MODE:STREAM\n" selects the continuous waveform stream used by
  ad7606_plot.py; "MODE:BURST\n" returns to triggered bursts.

  After a burst, the firmware waits out a holdoff/ring-down period and requires
  a quiet interval before re-arming, so one tap produces one burst. A trigger
  also needs several threshold crossings in a short window to reject isolated
  noise spikes.

  Wiring (unchanged):
    D7/DOUTA -> GP0 (PIO input)
    CS       -> GP1 (PIO side-set)
    RD/SCLK  -> GP2 (PIO side-set)
    CONVST   -> GP4 (PIO set pins)
    BUSY     -> GP5 (not used by the fixed timing loop)
    RESET    -> GP6
    RANGE    -> GND (-5 V to +5 V), OS0/1/2 -> GND, D8/DOUTB unconnected.

  NOTE: 100 kSPS is the verified-by-design target here. 150/200 kSPS need
  overlapping reads and are not enabled in this PIO program. Check timing with
  a scope before trying faster rates.
*/

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "ad7606_sampler.pio.h"

// ---------------- PIN CONFIGURATION ----------------

constexpr uint8_t PIN_MISO   = 0;   // DOUTA
constexpr uint8_t PIN_CS     = 1;
constexpr uint8_t PIN_SCLK   = 2;
constexpr uint8_t PIN_CONVST = 4;
constexpr uint8_t PIN_BUSY   = 5;   // input only / not used by PIO timing
constexpr uint8_t PIN_RESET  = 6;

// ---------------- ACQUISITION CONFIGURATION ----------------
// Keep these in sync with piezo_localizer.py.

constexpr uint32_t SAMPLE_RATE = 100000;
constexpr float    ADC_RANGE_VOLTS = 5.0f;

constexpr float PRE_TRIGGER_S = 0.006f;
constexpr float POST_TRIGGER_S = 0.030f;
constexpr uint32_t PRE_SAMPLES = 600;    // 0.006 * 100000
constexpr uint32_t POST_SAMPLES = 3000;  // 0.030 * 100000
constexpr uint32_t WINDOW_SAMPLES = PRE_SAMPLES + POST_SAMPLES;  // 3600

// Trigger on the DC-removed signal; the threshold can be changed over USB serial.
static float trigger_threshold_mv = 3.0f;
static float trigger_threshold_counts =
    trigger_threshold_mv * 0.001f * 32768.0f / ADC_RANGE_VOLTS;
static char serial_command[32];
static size_t serial_command_length = 0;

// After every burst (and at startup) ignore triggers while the tap rings down,
// then require a continuous quiet interval before re-arming. This prevents one
// physical tap from producing a chain of bursts.
constexpr uint32_t REARM_HOLD_SAMPLES = 12000;   // 120 ms at 100 kSPS
constexpr uint32_t REARM_QUIET_SAMPLES = 3000;   // 30 ms below threshold

// Reject isolated noise spikes: require several samples above threshold inside
// a short sliding window before accepting a trigger.
constexpr uint32_t TRIGGER_HIT_WINDOW = 8;       // 80 us at 100 kSPS
constexpr uint32_t TRIGGER_HITS_REQUIRED = 3;
constexpr uint32_t TRIGGER_HIT_MASK = (1u << TRIGGER_HIT_WINDOW) - 1u;

// Continuous waveform mode (ad7606_plot.py). Samples are decimated 2:1 and
// sent in AD76 packets of 512 samples (~10.24 ms per packet, 400 KB/s payload
// before small headers). Keep STREAM_DECIMATION in sync with ad7606_plot.py.
constexpr uint32_t STREAM_DECIMATION = 2;
constexpr uint32_t STREAM_PACKET_SAMPLES = 512;
static_assert((STREAM_DECIMATION & (STREAM_DECIMATION - 1u)) == 0,
              "STREAM_DECIMATION must be a power of two");

enum class AcquisitionMode : uint8_t {
  BURST,
  STREAM
};
static AcquisitionMode acquisition_mode = AcquisitionMode::BURST;

// High-pass used only for the firmware trigger detector (same idea as the PC:
// baseline += alpha * (x - baseline); hp = x - baseline).
constexpr float HP_TAU_S = 0.05f;
constexpr float HP_ALPHA = 0.0001999800027f;  // 1 - exp(-1/(100000*0.05))

// 32 KB DMA ring = 4096 samples at 2 uint32 words/sample = 40.96 ms.
// Must be larger than WINDOW_SAMPLES (36 ms) and power-of-two aligned.
constexpr uint32_t RING_SAMPLES = 4096;
constexpr uint32_t RING_WORDS = RING_SAMPLES * 2;
constexpr uint32_t RING_BYTES = RING_WORDS * 4;  // 32768
constexpr uint32_t RING_WORD_MASK = RING_WORDS - 1;
constexpr uint32_t RING_SAMPLE_MASK = RING_SAMPLES - 1;
constexpr uint32_t DMA_RING_BITS = 15;  // log2(32768 bytes)

struct __attribute__((packed)) PacketHeader {
  char magic[4];
  uint32_t firstSample;
  uint16_t count;
};

struct __attribute__((packed)) Sample {
  int16_t channel[4];
};

// Globals for PIO/DMA.
// Written by DMA hardware, read by the CPU, so keep it volatile.
alignas(RING_BYTES) static volatile uint32_t dma_ring[RING_WORDS];
static Sample burst_window[WINDOW_SAMPLES];
static Sample stream_packet[STREAM_PACKET_SAMPLES];

static PIO adc_pio = pio0;
static uint adc_sm = 0;
static uint adc_sm_offset = 0;
static int adc_dma_chan = -1;
static pio_sm_config adc_sm_config;
static uint32_t ring_base_addr = 0;

// ---------------- ADC RESET ----------------

static void resetADC() {
  pinMode(PIN_RESET, OUTPUT);
  digitalWrite(PIN_RESET, HIGH);
  delayMicroseconds(2);
  digitalWrite(PIN_RESET, LOW);
  delayMicroseconds(10);
}

// ---------------- PIO + DMA START/STOP ----------------

static void stopSampling() {
  pio_sm_set_enabled(adc_pio, adc_sm, false);
  dma_channel_abort(adc_dma_chan);

  // Force known-safe idle levels even if the state machine was stopped in
  // the middle of a conversion/read: CONVST low, CS high, SCLK high.
  uint32_t idle_mask =
      (1u << PIN_CS) | (1u << PIN_SCLK) | (1u << PIN_CONVST);
  pio_sm_set_pins_with_mask(
      adc_pio, adc_sm,
      (1u << PIN_CS) | (1u << PIN_SCLK),
      idle_mask);
}

static void startSampling() {
  pio_sm_set_enabled(adc_pio, adc_sm, false);
  dma_channel_abort(adc_dma_chan);

  pio_sm_clear_fifos(adc_pio, adc_sm);
  pio_sm_restart(adc_pio, adc_sm);

  // Reset to wrap_target and reload the configuration.
  pio_sm_init(adc_pio, adc_sm, adc_sm_offset, &adc_sm_config);

  dma_channel_config dc = dma_channel_get_default_config(adc_dma_chan);
  channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
  channel_config_set_read_increment(&dc, false);
  channel_config_set_write_increment(&dc, true);
  channel_config_set_dreq(&dc, pio_get_dreq(adc_pio, adc_sm, false));
  channel_config_set_ring(&dc, true, DMA_RING_BITS);  // wrap destination address

  // Large transfer count; the destination address wraps inside the 32 KB ring.
  dma_channel_configure(
      adc_dma_chan,
      &dc,
      dma_ring,                 // destination
      &adc_pio->rxf[adc_sm],    // source: PIO RX FIFO
      0xFFFFFFFFu,
      true                      // start now
  );

  pio_sm_set_enabled(adc_pio, adc_sm, true);
}

// ---------------- SEND ONE BURST PACKET ----------------

static void sendBurst(uint64_t window_start_index) {
  PacketHeader header = {
      {'A', 'D', '7', '6'},
      (uint32_t)window_start_index,
      (uint16_t)WINDOW_SAMPLES
  };

  Serial.write(reinterpret_cast<const uint8_t*>(&header), sizeof(header));
  Serial.write(reinterpret_cast<const uint8_t*>(burst_window),
               WINDOW_SAMPLES * sizeof(Sample));
  Serial.flush();
}

static void sendStreamPacket(uint32_t first_sample, uint32_t count) {
  PacketHeader header = {
      {'A', 'D', '7', '6'},
      first_sample,
      (uint16_t)count
  };

  Serial.write(reinterpret_cast<const uint8_t*>(&header), sizeof(header));
  Serial.write(reinterpret_cast<const uint8_t*>(stream_packet),
               count * sizeof(Sample));
}

static void handleSerialCommands() {
  while (Serial.available() > 0) {
    const char incoming = (char)Serial.read();
    if (incoming == '\r') continue;

    if (incoming == '\n') {
      serial_command[serial_command_length] = '\0';
      if (strncmp(serial_command, "TRIG:", 5) == 0) {
        char* end = nullptr;
        const float requested_mv = strtof(serial_command + 5, &end);
        if (end == serial_command + 5 || *end != '\0' ||
            !isfinite(requested_mv) || requested_mv < 0.1f ||
            requested_mv > ADC_RANGE_VOLTS * 1000.0f) {
          Serial.println("TRIG_ERROR: expected 0.1-5000 mV");
        } else {
          trigger_threshold_mv = requested_mv;
          trigger_threshold_counts =
              trigger_threshold_mv * 0.001f * 32768.0f / ADC_RANGE_VOLTS;
          acquisition_mode = AcquisitionMode::BURST;
          Serial.print("TRIG_OK:");
          Serial.println(trigger_threshold_mv, 1);
        }
      } else if (strcmp(serial_command, "MODE:STREAM") == 0) {
        acquisition_mode = AcquisitionMode::STREAM;
        Serial.println("MODE_OK:STREAM");
      } else if (strcmp(serial_command, "MODE:BURST") == 0) {
        acquisition_mode = AcquisitionMode::BURST;
        Serial.println("MODE_OK:BURST");
      } else if (strncmp(serial_command, "MODE:", 5) == 0) {
        Serial.println("MODE_ERROR: expected MODE:STREAM or MODE:BURST");
      }
      serial_command_length = 0;
      continue;
    }

    if (serial_command_length < sizeof(serial_command) - 1) {
      serial_command[serial_command_length++] = incoming;
    } else {
      serial_command_length = 0;
    }
  }
}

// Copy the triggered window out of the DMA ring (sampling is already stopped).
static void copyWindowFromRing(uint64_t window_start_index) {
  for (uint32_t n = 0; n < WINDOW_SAMPLES; n++) {
    uint64_t abs_index = window_start_index + n;
    uint32_t sample_slot = (uint32_t)(abs_index & RING_SAMPLE_MASK);
    uint32_t word0 = dma_ring[sample_slot * 2 + 0];
    uint32_t word1 = dma_ring[sample_slot * 2 + 1];

    burst_window[n].channel[0] = (int16_t)(word0 >> 16);   // V1 / Piezo 1
    burst_window[n].channel[1] = (int16_t)(word0 & 0xFFFF); // V2 / Piezo 2
    burst_window[n].channel[2] = (int16_t)(word1 >> 16);   // V3 / Piezo 3
    burst_window[n].channel[3] = (int16_t)(word1 & 0xFFFF); // V4 / Piezo 4
  }
}

// ---------------- SETUP ----------------

void setup() {
  pinMode(PIN_CS, OUTPUT);
  pinMode(PIN_CONVST, OUTPUT);
  pinMode(PIN_RESET, OUTPUT);
  pinMode(PIN_BUSY, INPUT);

  digitalWrite(PIN_CS, HIGH);
  digitalWrite(PIN_CONVST, LOW);
  digitalWrite(PIN_RESET, LOW);

  Serial.begin(115200);

  resetADC();

  // Wait briefly for the PC to open the USB serial port.
  uint32_t start = millis();
  while (!Serial && millis() - start < 5000) {
    delay(10);
  }
  delay(50);

  // ---- Claim PIO state machine and load the fixed-rate sampler ----------
  if (!pio_can_add_program(adc_pio, &ad7606_sampler_program)) {
    Serial.println("ERROR: not enough PIO instruction space");
    while (true) { delay(1000); }
  }
  adc_sm = pio_claim_unused_sm(adc_pio, true);
  adc_sm_offset = pio_add_program(adc_pio, &ad7606_sampler_program);

  pio_gpio_init(adc_pio, PIN_MISO);
  pio_gpio_init(adc_pio, PIN_CS);
  pio_gpio_init(adc_pio, PIN_SCLK);
  pio_gpio_init(adc_pio, PIN_CONVST);

  // Bypass the 2-cycle input synchroniser for the 12.5 MHz DOUTA sampling.
  hw_set_bits(&adc_pio->input_sync_bypass, 1u << PIN_MISO);

  // CS + SCLK are the two consecutive side-set pins GP1, GP2.
  pio_sm_set_consecutive_pindirs(adc_pio, adc_sm, PIN_CS, 2, true);
  pio_sm_set_consecutive_pindirs(adc_pio, adc_sm, PIN_CONVST, 1, true);
  pio_sm_set_consecutive_pindirs(adc_pio, adc_sm, PIN_MISO, 1, false);
  pio_sm_set_pins_with_mask(
      adc_pio, adc_sm, (1u << PIN_CS) | (1u << PIN_SCLK),
      (1u << PIN_CS) | (1u << PIN_SCLK));  // idle CS high, SCLK high

  adc_sm_config = ad7606_sampler_program_get_default_config(adc_sm_offset);
  sm_config_set_sideset_pins(&adc_sm_config, PIN_CS);   // bit0=CS, bit1=SCLK
  sm_config_set_set_pins(&adc_sm_config, PIN_CONVST, 1);
  sm_config_set_in_pins(&adc_sm_config, PIN_MISO);
  sm_config_set_in_shift(&adc_sm_config, false, true, 32); // MSB-first, autopush 32
  sm_config_set_fifo_join(&adc_sm_config, PIO_FIFO_JOIN_RX);

  // Program is written for a 150 MHz PIO clock. Scale the divider if the
  // system clock differs so the 100 kSPS period and 12.5 MHz SCLK stay exact.
  float div = (float)clock_get_hz(clk_sys) / 150000000.0f;
  sm_config_set_clkdiv(&adc_sm_config, div);

  pio_sm_init(adc_pio, adc_sm, adc_sm_offset, &adc_sm_config);

  adc_dma_chan = dma_claim_unused_channel(true);
  ring_base_addr = (uint32_t)(uintptr_t)dma_ring;

  Serial.println("AD7606 ready: 100000 SPS; MODE:STREAM for waveforms");
}

// ---------------- MAIN LOOP ----------------

void loop() {
  handleSerialCommands();

  static bool have_baseline = false;
  static float baseline[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  static uint32_t read_word_index = 0;
  static uint64_t sample_index = 0;
  static bool triggered = false;
  static uint64_t trigger_index = 0;
  static bool armed = false;
  static uint32_t quiet_samples = 0;
  static uint32_t hit_history = 0;
  static uint32_t stream_input_count = 0;
  static uint32_t stream_packet_count = 0;
  static uint32_t stream_packet_first_sample = 0;

  static bool running = false;
  static AcquisitionMode active_mode = AcquisitionMode::BURST;

  if (acquisition_mode != active_mode) {
    if (running) {
      stopSampling();
      running = false;
    }
    active_mode = acquisition_mode;
  }

  if (!running) {
    have_baseline = false;
    read_word_index = 0;
    sample_index = 0;
    triggered = false;
    trigger_index = 0;
    armed = false;
    quiet_samples = 0;
    hit_history = 0;
    stream_input_count = 0;
    stream_packet_count = 0;
    stream_packet_first_sample = 0;
    startSampling();
    running = true;
  }

  // Current DMA write position in words, wrapped to the ring.
  uint32_t write_word_index =
      ((dma_hw->ch[adc_dma_chan].write_addr - ring_base_addr) >> 2)
      & RING_WORD_MASK;

  uint32_t available_words =
      (write_word_index - read_word_index) & RING_WORD_MASK;

  if (available_words < 2) {
    return;  // wait for the next sample (2 words)
  }

  // Read one complete sample from the ring.
  uint32_t word0 = dma_ring[read_word_index];
  uint32_t word1 = dma_ring[(read_word_index + 1) & RING_WORD_MASK];
  read_word_index = (read_word_index + 2) & RING_WORD_MASK;

  // ---- Continuous waveform stream (ad7606_plot.py) ---------------------
  if (active_mode == AcquisitionMode::STREAM) {
    if (!Serial) {
      // Host disconnected: fall back to burst mode so the next tool starts
      // cleanly instead of leaving the device sending into an empty port.
      acquisition_mode = AcquisitionMode::BURST;
      return;
    }

    const bool keep_sample =
        ((stream_input_count & (STREAM_DECIMATION - 1u)) == 0u);
    stream_input_count++;

    if (!keep_sample) {
      return;
    }

    Sample s;
    s.channel[0] = (int16_t)(word0 >> 16);
    s.channel[1] = (int16_t)(word0 & 0xFFFF);
    s.channel[2] = (int16_t)(word1 >> 16);
    s.channel[3] = (int16_t)(word1 & 0xFFFF);
    stream_packet[stream_packet_count++] = s;

    if (stream_packet_count >= STREAM_PACKET_SAMPLES) {
      if (Serial) {
        sendStreamPacket(stream_packet_first_sample, stream_packet_count);
      }
      stream_packet_first_sample += stream_packet_count;
      stream_packet_count = 0;
    }
    return;
  }

  // ---- Triggered burst mode (localizer / calibrator) -------------------
  float raw[4];
  raw[0] = (float)(int16_t)(word0 >> 16);
  raw[1] = (float)(int16_t)(word0 & 0xFFFF);
  raw[2] = (float)(int16_t)(word1 >> 16);
  raw[3] = (float)(int16_t)(word1 & 0xFFFF);

  if (!have_baseline) {
    for (int ch = 0; ch < 4; ch++) baseline[ch] = raw[ch];
    have_baseline = true;
  }

  float hp[4];
  for (int ch = 0; ch < 4; ch++) {
    baseline[ch] += HP_ALPHA * (raw[ch] - baseline[ch]);
    hp[ch] = raw[ch] - baseline[ch];
  }

  float peak = fabsf(hp[0]);
  for (int ch = 1; ch < 4; ch++) {
    float a = fabsf(hp[ch]);
    if (a > peak) peak = a;
  }

  if (!triggered) {
    if (!armed) {
      // Wait out the post-burst/startup holdoff, then require the signal to
      // stay below the trigger level for REARM_QUIET_SAMPLES before arming.
      if (sample_index >= REARM_HOLD_SAMPLES) {
        if (peak < trigger_threshold_counts) {
          if (quiet_samples < REARM_QUIET_SAMPLES) quiet_samples++;
        } else {
          quiet_samples = 0;
        }
        if (quiet_samples >= REARM_QUIET_SAMPLES) {
          armed = true;
          hit_history = 0;
        }
      }
    } else if (sample_index >= PRE_SAMPLES) {
      const uint32_t hit =
          (peak >= trigger_threshold_counts) ? 1u : 0u;
      hit_history = ((hit_history << 1) | hit) & TRIGGER_HIT_MASK;
      if (__builtin_popcount(hit_history) >= TRIGGER_HITS_REQUIRED) {
        triggered = true;
        trigger_index = sample_index;
      }
    }
  }

  sample_index++;

  if (triggered && sample_index >= trigger_index + POST_SAMPLES) {
    // All window samples have been written to the ring.
    stopSampling();

    uint64_t window_start = trigger_index - PRE_SAMPLES;
    copyWindowFromRing(window_start);
    sendBurst(window_start);

    running = false;  // next loop() restarts cleanly and waits for the next tap
  }
}
