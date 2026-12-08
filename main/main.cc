#include "soc_estimator.h"
#include "coulomb.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"

static const char *TAG = "soc";

// ---------------- wiring / sensor settings ----------------
#define PIN_I2C_SDA       21
#define PIN_I2C_SCL       22
#define I2C_FREQ_HZ       400000
#define INA219_ADDR       0x40
#define SHUNT_OHMS        0.1f
#define CURRENT_SIGN      (-1.0f)   // model needs NEGATIVE current while discharging
#define CURRENT_OFFSET_A  0.0f      // zero-current offset, measure with no load
#define CELL_ON_VIN_PLUS  1         // 1: cell on VIN+, load on VIN- (adds the shunt drop back to V)
                                    // 0: cell on VIN-, load on VIN+ (then use CURRENT_SIGN +1)
#define T_FIXED_C         25.0f     // NTC removed for now

// ---------------- coulomb counting settings ----------------
#define CELL_CAPACITY_AH  3.0f      // usable capacity of YOUR cell (LG HG2 is rated 3.0 Ah; measure it)
#define CC_SOC_INIT       1.0f      // SOC at power-up: 1.0 only if the cell was fully charged and rested
#define CC_MAX_GAP_S      10.0f     // do not integrate across gaps longer than this

#define INA_REG_CONFIG 0x00
#define INA_REG_SHUNT  0x01
#define INA_REG_BUS    0x02

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_ina;

static esp_err_t rd16(uint8_t reg, uint16_t *out) {
  uint8_t rx[2];
  esp_err_t e = i2c_master_transmit_receive(s_ina, &reg, 1, rx, 2, 100);
  if (e == ESP_OK) *out = (uint16_t)((rx[0] << 8) | rx[1]);
  return e;
}

static esp_err_t wr16(uint8_t reg, uint16_t val) {
  uint8_t b[3] = {reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF)};
  return i2c_master_transmit(s_ina, b, 3, 100);
}

static esp_err_t ina219_init() {
  i2c_master_bus_config_t bus_cfg = {};
  bus_cfg.i2c_port = I2C_NUM_0;
  bus_cfg.sda_io_num = (gpio_num_t)PIN_I2C_SDA;
  bus_cfg.scl_io_num = (gpio_num_t)PIN_I2C_SCL;
  bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
  bus_cfg.glitch_ignore_cnt = 7;
  bus_cfg.flags.enable_internal_pullup = true;
  esp_err_t e = i2c_new_master_bus(&bus_cfg, &s_bus);
  if (e != ESP_OK) return e;

  i2c_device_config_t dev = {};
  dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev.scl_speed_hz = I2C_FREQ_HZ;
  dev.device_address = INA219_ADDR;
  e = i2c_master_bus_add_device(s_bus, &dev, &s_ina);
  if (e != ESP_OK) return e;

  if (i2c_master_probe(s_bus, INA219_ADDR, 100) != ESP_OK) {
    ESP_LOGE(TAG, "INA219 NOT found at 0x%02X - check wiring", INA219_ADDR);
    return ESP_ERR_NOT_FOUND;
  }
  // 16 V range, PGA /8 (+-320 mV), 128-sample averaging, continuous shunt+bus
  return wr16(INA_REG_CONFIG, 0x1FFF);
}

// ---------------- the three read functions ----------------
static esp_err_t read_voltage_v(float *v) {
  uint16_t bus;
  esp_err_t e = rd16(INA_REG_BUS, &bus);
  if (e == ESP_OK) *v = (float)(bus >> 3) * 0.004f;       // bits 15..3, LSB = 4 mV
  return e;
}

static esp_err_t read_current_a(float *i) {
  uint16_t sh;
  esp_err_t e = rd16(INA_REG_SHUNT, &sh);
  if (e == ESP_OK)                                         // shunt LSB = 10 uV
    *i = CURRENT_SIGN * ((int16_t)sh * 10e-6f / SHUNT_OHMS) - CURRENT_OFFSET_A;
  return e;
}

static float read_temp_c() { return T_FIXED_C; }

static void soc_task(void *) {
  if (!soc_init()) {
    ESP_LOGE(TAG, "model init failed");
    vTaskDelete(nullptr);
  }
  if (ina219_init() != ESP_OK) {
    ESP_LOGE(TAG, "INA219 init failed. Halting.");
    vTaskDelete(nullptr);
  }
  ESP_LOGI(TAG, "INA219 ready, temperature fixed at %.1f C", T_FIXED_C);

  CoulombCounter cc;
  cc_init(&cc, CELL_CAPACITY_AH, CC_SOC_INIT, CC_MAX_GAP_S);
  ESP_LOGI(TAG, "coulomb counter: %.2f Ah, start SOC %.0f %%", CELL_CAPACITY_AH, CC_SOC_INIT * 100.0f);
  printf("CSV_HEADER,t_s,V,I_A,T_C,SOC_ML_pct,SOC_CC_pct\n");

  const int64_t t0_us = esp_timer_get_time();
  int64_t last_us = t0_us;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));   // exactly 1 Hz, matches training

    float v, i;
    if (read_voltage_v(&v) != ESP_OK || read_current_a(&i) != ESP_OK) {
      ESP_LOGW(TAG, "INA219 read failed, skipping this second");
      continue;
    }
#if CELL_ON_VIN_PLUS
    v -= i * SHUNT_OHMS;                           // i is negative while discharging, so this adds the drop back
#endif
    if (v < 2.5f) {
      ESP_LOGW(TAG, "no cell detected (V=%.3f) - skipping", v);
      continue;
    }
    float t = read_temp_c();

    // ---- coulomb counting (real elapsed time, so skipped seconds are bridged correctly) ----
    const int64_t now_us = esp_timer_get_time();
    const float dt_s = (float)((now_us - last_us) / 1e6);
    last_us = now_us;
    cc_update(&cc, i, dt_s);
    const float soc_cc = (float)(cc.soc * 100.0);

    // ---- ML estimate ----
    float soc_ml = 0.0f;
    const bool ml_ok = soc_update(v, i, t, &soc_ml);
    soc_ml *= 100.0f;
    if (!ml_ok) {
      ESP_LOGE(TAG, "inference failed");
      continue;
    }

    const float t_s = (float)((now_us - t0_us) / 1e6);
    ESP_LOGI(TAG, "V=%.3f V  I=%+.3f A  | ML=%.1f %%  CC=%.1f %%  diff(ML-CC)=%+.1f %%  net=%+.3f Ah",
             v, i, soc_ml, soc_cc, soc_ml - soc_cc, (float)(cc.net_as / 3600.0));
    printf("CSV,%.0f,%.4f,%.4f,%.1f,%.2f,%.2f\n", t_s, v, i, t, soc_ml, soc_cc);

    if (i > 0.05f)
      ESP_LOGW(TAG, "current is positive (charging?) - ML is discharge-only, trust CC only");
  }
}

extern "C" void app_main(void) {
  xTaskCreate(soc_task, "soc", 8192, nullptr, 5, nullptr);
}
