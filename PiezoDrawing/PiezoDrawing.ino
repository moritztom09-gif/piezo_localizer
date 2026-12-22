/*
  AD7606 + RP2350 (Waveshare RP2350 Zero Mini) 100 kSPS continuous stream.

  The PIO0 sampler generates CONVST/CS/SCLK and reads DOUTA (GP0) and DOUTB
  (GP7) in parallel at exactly 100 kSPS (fixed 1500-cycle period at the
  150 MHz PIO reference). 32 SCLK cycles per sample instead of 64.
  On the 8-channel AD7606 the first 32 SCLK cycles carry V1,V2 on DOUTA and
  V5,V6 on DOUTB, so the analog inputs are wired as:
    V1 = Piezo 1, V2 = Piezo 2, V5 = Piezo 3, V6 = Piezo 4
    (V3, V4, V7, V8 unused -> tie to AGND/GND).
  DMA streams the PIO RX FIFO into a 32 KB RAM ring buffer.  The CPU copies
  each complete sample into 512-sample AD76 packets and writes them to USB
  serial continuously:

      "AD76" + uint32 firstSample + uint16 count + count * 4 int16

  There is no firmware trigger or capture buffering: piezo_localizer.py and
  piezo_calibrate_speed.py run the high-pass trigger on the PC from this
  continuous stream and assemble 6 ms pre + 30 ms post windows (3600 samples
  at 100 kSPS).  ad7606_plot.py displays the same stream as live waveforms.

  Keep SAMPLE_RATE and the packet layout in sync with piezo_localizer.py.

  Wiring (unchanged except DOUTB):
    D7/DOUTA -> GP0 (PIO input)
    D8/DOUTB -> GP7 (PIO input, V5/V6 in parallel with DOUTA V1/V2)
    CS       -> GP1 (PIO side-set)
    RD/SCLK  -> GP2 (PIO side-set)
    CONVST   -> GP4 (PIO set pins)
    BUSY     -> GP5 (not used by the fixed timing loop)
    RESET    -> GP6
    RANGE    -> GND (-5 V to +5 V), OS0/1/2 -> GND.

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
constexpr uint8_t PIN_DOUTB  = 7;   // D8 / DOUTB (V3/V4 in parallel with V1/V2)
constexpr uint8_t PIN_CONVST = 4;
constexpr uint8_t PIN_BUSY   = 5;   // input only / not used by PIO timing
constexpr uint8_t PIN_RESET  = 6;

// ---------------- ACQUISITION CONFIGURATION ----------------
// Keep these in sync with piezo_localizer.py.

constexpr uint32_t SAMPLE_RATE = 100000;
constexpr float    ADC_RANGE_VOLTS = 5.0f;

// Continuous stream packet size: 512 samples = 5.12 ms at 100 kSPS.
// Payload is 512 * 8 + 10 = 4106 bytes (~400 KB/s).
constexpr uint32_t STREAM_PACKET_SAMPLES = 512;

// 32 KB DMA ring is the hardware maximum (RING_SIZE is 4 bits: 2^15 bytes).
// 8 words/sample (dual DOUT) => 1024 samples = 8192 words = 32768 bytes
// = 10.24 ms of buffering.
constexpr uint32_t RING_SAMPLES = 1024;
constexpr uint32_t RING_WORDS = RING_SAMPLES * 8;
constexpr uint32_t RING_BYTES = RING_WORDS * 4;  // 32768
constexpr uint32_t RING_WORD_MASK = RING_WORDS - 1;
constexpr uint32_t DMA_RING_BITS = 15;  // log2(32768 bytes), max supported

struct __attribute__((packed)) PacketHeader {
  char magic[4];
  uint32_t firstSample;
  uint16_t count;
};

struct __attribute__((packed)) Sample {
  int16_t channel[4];
};

// Written by DMA hardware, read by the CPU, so keep it volatile.
alignas(RING_BYTES) static volatile uint32_t dma_ring[RING_WORDS];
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

// ---------------- PIO + DMA START ----------------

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

// ---------------- SEND ONE STREAM PACKET ----------------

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

// ---------------- UNPACK ONE CHANNEL FROM THE DUAL-DOUT WORDS ---------------
//
// Each SCLK cycle samples GP0..GP7 as one byte: bit0 = DOUTA, bit7 = DOUTB
// (the other bits are control pins and are ignored).  The PIO autopushes
// every 4 bytes, so one sample is eight 32-bit words covering SCLK cycles
// 0..31.  Four nibbles (one per word) form one 16-bit channel, MSB first.
//
// start_word = 0 for the first half (cycles 0..15), 4 for the second half
// (cycles 16..31).

static inline uint16_t extractChannel(const uint32_t words[8],
                                      uint8_t start_word, bool doutb) {
  uint16_t value = 0;
  for (uint8_t i = 0; i < 4; i++) {
    uint32_t w = words[start_word + i];
    uint8_t nibble;
    if (doutb) {
      nibble = (uint8_t)((((w >> 31) & 1u) << 3) |
                         (((w >> 23) & 1u) << 2) |
                         (((w >> 15) & 1u) << 1) |
                         (((w >> 7) & 1u)));
    } else {
      nibble = (uint8_t)((((w >> 24) & 1u) << 3) |
                         (((w >> 16) & 1u) << 2) |
                         (((w >> 8) & 1u) << 1) |
                         (w & 1u));
    }
    value = (uint16_t)((value << 4) | nibble);
  }
  return value;
}

// ---------------- SETUP ----------------

void setup() {
  pinMode(PIN_CS, OUTPUT);
  pinMode(PIN_CONVST, OUTPUT);
  pinMode(PIN_RESET, OUTPUT);
  pinMode(PIN_BUSY, INPUT);
  pinMode(3, OUTPUT);   // unused GP3: drive low so the 8-bit PIO read is quiet
  digitalWrite(3, LOW);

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
  pio_gpio_init(adc_pio, PIN_DOUTB);
  pio_gpio_init(adc_pio, PIN_CS);
  pio_gpio_init(adc_pio, PIN_SCLK);
  pio_gpio_init(adc_pio, PIN_CONVST);

  // Bypass the 2-cycle input synchroniser for the 12.5 MHz DOUTA/DOUTB
  // sampling (GP0 and GP7).
  hw_set_bits(&adc_pio->input_sync_bypass,
              (1u << PIN_MISO) | (1u << PIN_DOUTB));

  // CS + SCLK are the two consecutive side-set pins GP1, GP2.
  pio_sm_set_consecutive_pindirs(adc_pio, adc_sm, PIN_CS, 2, true);
  pio_sm_set_consecutive_pindirs(adc_pio, adc_sm, PIN_CONVST, 1, true);
  pio_sm_set_consecutive_pindirs(adc_pio, adc_sm, PIN_MISO, 1, false);
  pio_sm_set_consecutive_pindirs(adc_pio, adc_sm, PIN_DOUTB, 1, false);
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

  startSampling();

  Serial.println("AD7606 ready: 100000 SPS continuous stream (dual DOUT)");
}

// ---------------- MAIN LOOP ----------------

void loop() {
  static uint32_t read_word_index = 0;
  static uint64_t sample_index = 0;
  static uint32_t stream_packet_count = 0;
  static uint32_t stream_packet_first_sample = 0;

  // Current DMA write position in words, wrapped to the ring.
  uint32_t write_word_index =
      ((dma_hw->ch[adc_dma_chan].write_addr - ring_base_addr) >> 2)
      & RING_WORD_MASK;

  uint32_t available_words =
      (write_word_index - read_word_index) & RING_WORD_MASK;

  if (available_words < 8) {
    return;  // wait for the next complete sample (8 words in dual-DOUT mode)
  }

  // Read one complete sample from the ring (8 words in dual-DOUT mode).
  uint32_t raw_words[8];
  for (uint32_t i = 0; i < 8; i++) {
    raw_words[i] = dma_ring[(read_word_index + i) & RING_WORD_MASK];
  }
  read_word_index = (read_word_index + 8) & RING_WORD_MASK;

  const uint32_t abs_index = (uint32_t)sample_index;
  sample_index++;

  // Host disconnected: drain the ring but drop any partial packet.
  if (!Serial) {
    stream_packet_count = 0;
    return;
  }

  if (stream_packet_count == 0) {
    stream_packet_first_sample = abs_index;
  }

  Sample s;
  s.channel[0] = (int16_t)extractChannel(raw_words, 0, false);  // V1 / Piezo 1
  s.channel[1] = (int16_t)extractChannel(raw_words, 4, false);  // V2 / Piezo 2
  s.channel[2] = (int16_t)extractChannel(raw_words, 0, true);   // V3 / Piezo 3
  s.channel[3] = (int16_t)extractChannel(raw_words, 4, true);   // V4 / Piezo 4
  stream_packet[stream_packet_count++] = s;

  if (stream_packet_count >= STREAM_PACKET_SAMPLES) {
    sendStreamPacket(stream_packet_first_sample, stream_packet_count);
    stream_packet_count = 0;
  }
}
