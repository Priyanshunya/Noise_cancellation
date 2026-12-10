#include <Arduino.h>
#include <math.h>
#include <atomic>
#include "driver/i2s_std.h"

constexpr gpio_num_t MIC_BCLK = GPIO_NUM_4;
constexpr gpio_num_t MIC_WS   = GPIO_NUM_5;
constexpr gpio_num_t MIC_DIN  = GPIO_NUM_6;

constexpr gpio_num_t AMP_BCLK = GPIO_NUM_12;
constexpr gpio_num_t AMP_LRC  = GPIO_NUM_13;
constexpr gpio_num_t AMP_DOUT = GPIO_NUM_14;
constexpr int        AMP_SD   = 11;

constexpr uint32_t FS        = 48000;
constexpr size_t   FRAME_LEN = 16;
constexpr size_t   DELAY_MAX = 64;
constexpr size_t   SNAP_LEN  = 64;

i2s_chan_handle_t rx_chan = nullptr;
i2s_chan_handle_t tx_chan = nullptr;

std::atomic<bool>  g_anc{true};
std::atomic<bool>  g_inv{true};
std::atomic<bool>  g_mute{false};
std::atomic<bool>  g_vad{true};
std::atomic<float> g_gain{0.55f};
std::atomic<float> g_hpf{45.0f};
std::atomic<float> g_lpf{420.0f};
std::atomic<float> g_vthr{0.85f};
std::atomic<float> g_duck{0.20f};
std::atomic<int>   g_delay{8};

struct FramePacket {
  float    in_db;
  float    band_db;
  float    out_db;
  float    v_ratio;
  float    eff_gain;
  uint32_t dsp_us;
  int      delay_smp;
  float    hpf_hz;
  float    lpf_hz;
  bool     anc;
  bool     inv;
  bool     vad;
  bool     mute;
  int16_t  in_wave[SNAP_LEN];
  int16_t  out_wave[SNAP_LEN];
};

QueueHandle_t tx_queue = nullptr;

struct BiquadLPF {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f;
  float z1 = 0.0f, z2 = 0.0f;

  void update(float fc) {
    fc = constrain(fc, 100.0f, 1200.0f);
    float w0 = 2.0f * (float)M_PI * fc / (float)FS;
    float c = cosf(w0);
    float alpha = sinf(w0) / 1.41421356f;
    float a0 = 1.0f + alpha;
    b0 = ((1.0f - c) * 0.5f) / a0;
    b1 = (1.0f - c) / a0;
    b2 = b0;
    a1 = (-2.0f * c) / a0;
    a2 = (1.0f - alpha) / a0;
  }

  inline float step(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

void setupI2S() {
  i2s_chan_config_t rx_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  rx_cfg.dma_desc_num = 4;
  rx_cfg.dma_frame_num = FRAME_LEN;
  ESP_ERROR_CHECK(i2s_new_channel(&rx_cfg, nullptr, &rx_chan));

  i2s_std_config_t rx_std = {};
  rx_std.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(FS);
  rx_std.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
  rx_std.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
  rx_std.gpio_cfg = { I2S_GPIO_UNUSED, MIC_BCLK, MIC_WS, I2S_GPIO_UNUSED, MIC_DIN, {false, false, false} };
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &rx_std));
  ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));

  i2s_chan_config_t tx_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  tx_cfg.dma_desc_num = 4;
  tx_cfg.dma_frame_num = FRAME_LEN;
  ESP_ERROR_CHECK(i2s_new_channel(&tx_cfg, &tx_chan, nullptr));

  i2s_std_config_t tx_std = {};
  tx_std.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(FS);
  tx_std.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  tx_std.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
  tx_std.gpio_cfg = { I2S_GPIO_UNUSED, AMP_BCLK, AMP_LRC, AMP_DOUT, I2S_GPIO_UNUSED, {false, false, false} };
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_chan, &tx_std));
  ESP_ERROR_CHECK(i2s_channel_enable(tx_chan));
}

void dspTask(void *arg) {
  int32_t rx[FRAME_LEN];
  int16_t tx[FRAME_LEN];
  float ring[DELAY_MAX] = {0.0f};
  size_t r_idx = 0;

  FramePacket snap = {};
  size_t s_idx = 0;
  uint8_t s_skip = 0;

  BiquadLPF lpf;
  float cur_lpf = g_lpf.load(std::memory_order_relaxed);
  lpf.update(cur_lpf);

  float cur_hpf = g_hpf.load(std::memory_order_relaxed);
  float hpf_a = 1.0f / (1.0f + (2.0f * (float)M_PI * cur_hpf / (float)FS));

  float dc_x = 0.0f, dc_y = 0.0f;
  float v_x = 0.0f, v_y = 0.0f;
  float duck = 1.0f;
  bool cur_mute = false;

  constexpr float V_ALPHA = 0.927f;
  constexpr float INV_24  = 1.0f / 8388608.0f;

  float acc_in = 0.0f, acc_band = 0.0f, acc_out = 0.0f;

  while (true) {
    size_t n_read = 0;
    if (i2s_channel_read(rx_chan, rx, sizeof(rx), &n_read, portMAX_DELAY) != ESP_OK) {
      continue;
    }

    uint32_t t0 = micros();

    bool mute = g_mute.load(std::memory_order_relaxed);
    if (mute != cur_mute) {
      digitalWrite(AMP_SD, mute ? LOW : HIGH);
      cur_mute = mute;
    }

    float new_lpf = g_lpf.load(std::memory_order_relaxed);
    if (fabsf(new_lpf - cur_lpf) > 1.0f) {
      lpf.update(new_lpf);
      cur_lpf = new_lpf;
    }

    float new_hpf = g_hpf.load(std::memory_order_relaxed);
    if (fabsf(new_hpf - cur_hpf) > 1.0f) {
      hpf_a = 1.0f / (1.0f + (2.0f * (float)M_PI * new_hpf / (float)FS));
      cur_hpf = new_hpf;
    }

    bool  anc   = g_anc.load(std::memory_order_relaxed);
    bool  inv   = g_inv.load(std::memory_order_relaxed);
    bool  vad   = g_vad.load(std::memory_order_relaxed);
    float gain  = g_gain.load(std::memory_order_relaxed);
    float vthr  = g_vthr.load(std::memory_order_relaxed);
    float d_min = g_duck.load(std::memory_order_relaxed);
    int   d_smp = constrain(g_delay.load(std::memory_order_relaxed), 0, (int)DELAY_MAX - 1);
    float pol   = inv ? -1.0f : 1.0f;

    float f_in = 0.0f, f_out = 0.0f;
    float b_sq = 0.0f, v_sq = 0.0f;

    for (size_t i = 0; i < FRAME_LEN; ++i) {
      float x = (float)(rx[i] >> 8) * INV_24;

      float x_hp = hpf_a * (dc_y + x - dc_x);
      dc_x = x;
      dc_y = x_hp;

      float x_band = lpf.step(x_hp);

      float x_v = V_ALPHA * (v_y + x_hp - v_x);
      v_x = x_hp;
      v_y = x_v;

      ring[r_idx] = x_band;
      float aligned = ring[(r_idx + DELAY_MAX - d_smp) % DELAY_MAX];
      r_idx = (r_idx + 1) % DELAY_MAX;

      float y = (anc && !mute) ? tanhf(pol * aligned * gain * duck) : 0.0f;
      tx[i] = (int16_t)(y * 32767.0f);

      f_in     += x_hp;
      f_out    += y;
      acc_in   += x_hp * x_hp;
      acc_band += x_band * x_band;
      acc_out  += y * y;
      b_sq     += x_band * x_band;
      v_sq     += x_v * x_v;
    }

    float v_ratio = sqrtf((v_sq + 1e-12f) / (b_sq + 1e-12f));
    float target_duck = (vad && v_ratio > vthr) ? d_min : 1.0f;
    duck += ((target_duck < duck) ? 0.25f : 0.02f) * (target_duck - duck);

    snap.in_wave[s_idx]  = (int16_t)constrain((f_in / FRAME_LEN) * 1000.0f, -1000.0f, 1000.0f);
    snap.out_wave[s_idx] = (int16_t)constrain((f_out / FRAME_LEN) * 1000.0f, -1000.0f, 1000.0f);
    s_idx++;

    uint32_t dt = micros() - t0;

    size_t n_written = 0;
    i2s_channel_write(tx_chan, tx, sizeof(tx), &n_written, portMAX_DELAY);

    if (s_idx >= SNAP_LEN) {
      s_idx = 0;
      if (++s_skip >= 4) {
        s_skip = 0;
        const float n_tot = (float)(SNAP_LEN * FRAME_LEN * 4);
        snap.in_db     = 20.0f * log10f(sqrtf(acc_in / n_tot) + 1e-7f);
        snap.band_db   = 20.0f * log10f(sqrtf(acc_band / n_tot) + 1e-7f);
        snap.out_db    = 20.0f * log10f(sqrtf(acc_out / n_tot) + 1e-7f);
        snap.v_ratio   = v_ratio;
        snap.eff_gain  = gain * duck;
        snap.dsp_us    = dt;
        snap.delay_smp = d_smp;
        snap.hpf_hz    = cur_hpf;
        snap.lpf_hz    = cur_lpf;
        snap.anc       = anc;
        snap.inv       = inv;
        snap.vad       = vad;
        snap.mute      = mute;
        xQueueOverwrite(tx_queue, &snap);
        acc_in = acc_band = acc_out = 0.0f;
      }
    }
  }
}

void handleCmd(String line) {
  line.trim();
  line.toUpperCase();
  if (line == "RESET") {
    g_anc.store(true);
    g_inv.store(true);
    g_mute.store(false);
    g_vad.store(true);
    g_gain.store(0.55f);
    g_hpf.store(45.0f);
    g_lpf.store(420.0f);
    g_vthr.store(0.85f);
    g_duck.store(0.20f);
    g_delay.store(8);
    return;
  }

  int sp = line.indexOf(' ');
  if (sp < 1) return;
  String k = line.substring(0, sp);
  String v = line.substring(sp + 1);

  if (k == "ANC")   g_anc.store(v.toInt() != 0);
  if (k == "PHASE") g_inv.store(v.toInt() != 0);
  if (k == "MUTE")  g_mute.store(v.toInt() != 0);
  if (k == "VAD")   g_vad.store(v.toInt() != 0);
  if (k == "GAIN")  g_gain.store(constrain(v.toFloat(), 0.0f, 1.5f));
  if (k == "HPF")   g_hpf.store(constrain(v.toFloat(), 20.0f, 150.0f));
  if (k == "LPF")   g_lpf.store(constrain(v.toFloat(), 100.0f, 1200.0f));
  if (k == "VTHR")  g_vthr.store(constrain(v.toFloat(), 0.30f, 2.00f));
  if (k == "DUCK")  g_duck.store(constrain(v.toFloat(), 0.0f, 1.0f));
  if (k == "DELAY") g_delay.store(constrain(v.toInt(), 0, (int)DELAY_MAX - 1));
}

void serialTask(void *arg) {
  FramePacket pkt;
  String cmd;
  static char out_buf[1100];

  while (true) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\n' || c == '\r') {
        if (cmd.length() > 0) {
          handleCmd(cmd);
          cmd = "";
        }
      } else if (cmd.length() < 48) {
        cmd += c;
      }
    }

    if (xQueueReceive(tx_queue, &pkt, pdMS_TO_TICKS(20)) == pdTRUE) {
      int p = snprintf(out_buf, sizeof(out_buf),
                       "F|%.1f,%.1f,%.1f,%.2f,%.2f,%lu,%d,%.0f,%.0f,%d,%d,%d,%d|",
                       pkt.in_db, pkt.band_db, pkt.out_db,
                       pkt.v_ratio, pkt.eff_gain, (unsigned long)pkt.dsp_us,
                       pkt.delay_smp, pkt.hpf_hz, pkt.lpf_hz,
                       pkt.anc ? 1 : 0, pkt.inv ? 1 : 0,
                       pkt.vad ? 1 : 0, pkt.mute ? 1 : 0);

      for (size_t i = 0; i < SNAP_LEN; ++i) {
        p += snprintf(out_buf + p, sizeof(out_buf) - p, "%s%d", i ? "," : "", pkt.in_wave[i]);
      }
      p += snprintf(out_buf + p, sizeof(out_buf) - p, "|");
      for (size_t i = 0; i < SNAP_LEN; ++i) {
        p += snprintf(out_buf + p, sizeof(out_buf) - p, "%s%d", i ? "," : "", pkt.out_wave[i]);
      }
      out_buf[p++] = '\n';
      Serial.write((const uint8_t *)out_buf, p);
    }
  }
}

void setup() {
  pinMode(AMP_SD, OUTPUT);
  digitalWrite(AMP_SD, LOW);

  Serial.begin(115200);
  delay(200);

  tx_queue = xQueueCreate(1, sizeof(FramePacket));
  setupI2S();

  delay(50);
  digitalWrite(AMP_SD, HIGH);

  xTaskCreatePinnedToCore(dspTask,    "dsp",    8192, nullptr, 24, nullptr, 1);
  xTaskCreatePinnedToCore(serialTask, "serial", 8192, nullptr, 1,  nullptr, 0);
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}
