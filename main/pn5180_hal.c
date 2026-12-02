#include "pn5180_hal.h"
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static spi_device_handle_t s_spi_dev = NULL;

static bool wait_busy_level(int level, uint32_t timeout_ms) {
    int64_t start = esp_timer_get_time();
    int64_t timeout_us = (int64_t)timeout_ms * 1000;
    while (gpio_get_level(PIN_PN5180_BUSY) != level) {
        if ((esp_timer_get_time() - start) >= timeout_us) {
            return false;
        }
        esp_rom_delay_us(10);
    }
    return true;
}

bool pn5180_command(const uint8_t *tx, uint8_t tx_len, uint8_t *rx, uint8_t rx_len) {
    if (!wait_busy_level(0, PN5180_BUSY_TIMEOUT_MS)) return false;

    gpio_set_level(PIN_PN5180_NSS, 0);
    esp_rom_delay_us(2000);

    spi_transaction_t t1;
    memset(&t1, 0, sizeof(t1));
    t1.length = tx_len * 8;
    t1.tx_buffer = tx;
    esp_err_t ret = spi_device_polling_transmit(s_spi_dev, &t1);
    if (ret != ESP_OK) {
        gpio_set_level(PIN_PN5180_NSS, 1);
        return false;
    }

    if (!wait_busy_level(1, PN5180_BUSY_TIMEOUT_MS)) {
        gpio_set_level(PIN_PN5180_NSS, 1);
        return false;
    }

    gpio_set_level(PIN_PN5180_NSS, 1);
    esp_rom_delay_us(1000);

    if (!wait_busy_level(0, PN5180_BUSY_TIMEOUT_MS)) {
        gpio_set_level(PIN_PN5180_NSS, 1);
        return false;
    }

    if (rx_len > 0 && rx != NULL) {
        gpio_set_level(PIN_PN5180_NSS, 0);
        esp_rom_delay_us(2000);

        uint8_t dummy_tx[rx_len];
        memset(dummy_tx, 0xFF, rx_len);

        spi_transaction_t t2;
        memset(&t2, 0, sizeof(t2));
        t2.length = rx_len * 8;
        t2.tx_buffer = dummy_tx;
        t2.rx_buffer = rx;
        ret = spi_device_polling_transmit(s_spi_dev, &t2);
        if (ret != ESP_OK) {
            gpio_set_level(PIN_PN5180_NSS, 1);
            return false;
        }

        if (!wait_busy_level(1, PN5180_BUSY_TIMEOUT_MS)) {
            gpio_set_level(PIN_PN5180_NSS, 1);
            return false;
        }

        gpio_set_level(PIN_PN5180_NSS, 1);
        esp_rom_delay_us(1000);

        if (!wait_busy_level(0, PN5180_BUSY_TIMEOUT_MS)) {
            return false;
        }
    }

    return true;
}

bool pn5180_read_register(uint8_t reg, uint32_t *val) {
    uint8_t cmd[2] = { CMD_READ_REGISTER, reg };
    uint8_t rx[4] = {0};
    if (!pn5180_command(cmd, 2, rx, 4)) return false;
    *val = (uint32_t)rx[0] | ((uint32_t)rx[1] << 8) | ((uint32_t)rx[2] << 16) | ((uint32_t)rx[3] << 24);
    return true;
}

bool pn5180_write_register(uint8_t reg, uint32_t val) {
    uint8_t cmd[6] = {
        CMD_WRITE_REGISTER, reg,
        (uint8_t)(val & 0xFF), (uint8_t)((val >> 8) & 0xFF),
        (uint8_t)((val >> 16) & 0xFF), (uint8_t)((val >> 24) & 0xFF)
    };
    return pn5180_command(cmd, 6, NULL, 0);
}

bool pn5180_write_register_or(uint8_t reg, uint32_t mask) {
    uint8_t cmd[6] = {
        CMD_WRITE_REGISTER_OR_MASK, reg,
        (uint8_t)(mask & 0xFF), (uint8_t)((mask >> 8) & 0xFF),
        (uint8_t)((mask >> 16) & 0xFF), (uint8_t)((mask >> 24) & 0xFF)
    };
    return pn5180_command(cmd, 6, NULL, 0);
}

bool pn5180_write_register_and(uint8_t reg, uint32_t mask) {
    uint8_t cmd[6] = {
        CMD_WRITE_REGISTER_AND_MASK, reg,
        (uint8_t)(mask & 0xFF), (uint8_t)((mask >> 8) & 0xFF),
        (uint8_t)((mask >> 16) & 0xFF), (uint8_t)((mask >> 24) & 0xFF)
    };
    return pn5180_command(cmd, 6, NULL, 0);
}

bool pn5180_read_eeprom(uint8_t addr, uint8_t *data, uint8_t len) {
    uint8_t cmd[3] = { CMD_READ_EEPROM, addr, len };
    return pn5180_command(cmd, 3, data, len);
}

bool pn5180_load_rf_config(uint8_t tx_conf, uint8_t rx_conf) {
    uint8_t cmd[3] = { CMD_LOAD_RF_CONFIG, tx_conf, rx_conf };
    return pn5180_command(cmd, 3, NULL, 0);
}

bool pn5180_rf_field_on(void) {
    const uint8_t cmd[] = { CMD_RF_ON, 0x00 };
    if (!pn5180_command(cmd, sizeof(cmd), NULL, 0)) return false;

    uint32_t irq = 0;
    int64_t start = esp_timer_get_time();
    while ((esp_timer_get_time() - start) < 1500000) {
        if (pn5180_read_register(REG_IRQ_STATUS, &irq) && (irq & IRQ_TX_RFON)) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    pn5180_write_register(REG_IRQ_CLEAR, IRQ_TX_RFON);
    return true;
}

bool pn5180_rf_field_off(void) {
    const uint8_t cmd[] = { CMD_RF_OFF, 0x00 };
    return pn5180_command(cmd, sizeof(cmd), NULL, 0);
}

uint16_t pn5180_get_agc(void) {
    uint32_t rf_stat = 0;
    if (!pn5180_read_register(REG_RF_STATUS, &rf_stat)) return 0;
    return (uint16_t)(rf_stat & 0x3FF);
}

bool pn5180_send_data(const uint8_t *data, size_t len, uint8_t valid_bits) {
    if (len > 260) return false;
    uint8_t buffer[len + 2];
    buffer[0] = CMD_SEND_DATA;
    buffer[1] = valid_bits;
    for (size_t i = 0; i < len; i++) buffer[2 + i] = data[i];

    pn5180_write_register_and(REG_SYSTEM_CONFIG, 0xFFFFFFF8);  // Idle / StopCom
    pn5180_write_register_or(REG_SYSTEM_CONFIG, 0x00000003);   // Transceive command

    return pn5180_command(buffer, len + 2, NULL, 0);
}

bool pn5180_read_data(size_t len, uint8_t *buffer) {
    uint8_t cmd[2] = { CMD_READ_DATA, 0x00 };
    return pn5180_command(cmd, sizeof(cmd), buffer, len);
}

int pn5180_transceive_rf(const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_max_len, uint32_t timeout_ms) {
    pn5180_write_register(REG_IRQ_CLEAR, 0xFFFFFFFFUL);

    if (!pn5180_send_data(tx, tx_len, 0x00)) {
        return -1;
    }

    uint32_t irq_status = 0;
    int64_t start_time = esp_timer_get_time();
    int64_t timeout_us = (int64_t)timeout_ms * 1000;
    bool rx_done = false;

    while ((esp_timer_get_time() - start_time) < timeout_us) {
        if (pn5180_read_register(REG_IRQ_STATUS, &irq_status)) {
            if (irq_status & IRQ_RX) {
                rx_done = true;
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    if (!rx_done) {
        return 0; // Timeout
    }

    uint32_t rx_status = 0;
    if (!pn5180_read_register(REG_RX_STATUS, &rx_status)) {
        return -1;
    }

    uint16_t len = (uint16_t)(rx_status & 0x1FF);
    if (len == 0) return 0;
    if (len > rx_max_len) len = rx_max_len;

    if (!pn5180_read_data(len, rx)) {
        return -1;
    }

    return len;
}


/* ===== PICO diag: 引脚电气自检（上拉/下拉对比） ===== */
static void pico_probe_pin(int pin, const char *name) {
    gpio_config_t c1 = { .pin_bit_mask = (1ULL << pin), .mode = GPIO_MODE_INPUT,
                         .pull_up_en = GPIO_PULLUP_ENABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE };
    gpio_config(&c1);
    vTaskDelay(pdMS_TO_TICKS(3));
    int up = gpio_get_level(pin);

    gpio_config_t c2 = { .pin_bit_mask = (1ULL << pin), .mode = GPIO_MODE_INPUT,
                         .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_ENABLE };
    gpio_config(&c2);
    vTaskDelay(pdMS_TO_TICKS(3));
    int dn = gpio_get_level(pin);

    const char *verdict = "FLOATING: no chip / wire off";
    if (up == 0 && dn == 0) verdict = "DRIVEN LOW  -> chip alive!";
    else if (up == 1 && dn == 1) verdict = "DRIVEN HIGH";
    printf("[DIAG] %-5s GPIO%-2d  up=%d dn=%d  %s\n", name, pin, up, dn, verdict);
}



/* ===== PICO diag: 软件 bit-bang SPI（绕开硬件 SPI 外设） ===== */
static void pico_bb_delay(void) { esp_rom_delay_us(20); }

static uint8_t pico_bb_xfer(uint8_t out) {
    uint8_t in = 0;
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(PIN_PN5180_MOSI, (out >> i) & 1);
        pico_bb_delay();
        gpio_set_level(PIN_PN5180_SCK, 1);
        pico_bb_delay();
        if (gpio_get_level(PIN_PN5180_MISO)) in |= (uint8_t)(1 << i);
        gpio_set_level(PIN_PN5180_SCK, 0);
        pico_bb_delay();
    }
    return in;
}

void pn5180_bitbang_test(void) {
    /* 把 SPI 三根切成普通 GPIO */
    gpio_config_t oc = { .pin_bit_mask = (1ULL << PIN_PN5180_SCK) |
                                        (1ULL << PIN_PN5180_MOSI) |
                                        (1ULL << PIN_PN5180_NSS),
                         .mode = GPIO_MODE_OUTPUT };
    gpio_config(&oc);
    gpio_config_t ic = { .pin_bit_mask = (1ULL << PIN_PN5180_MISO),
                         .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&ic);
    esp_rom_delay_us(500);
    int miso_up = gpio_get_level(PIN_PN5180_MISO);
    gpio_config_t ic2 = { .pin_bit_mask = (1ULL << PIN_PN5180_MISO),
                          .mode = GPIO_MODE_INPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE };
    gpio_config(&ic2);
    esp_rom_delay_us(500);
    int miso_dn = gpio_get_level(PIN_PN5180_MISO);
    gpio_config(&ic);
    printf("[DIAG-BB0] v2  MISO(GPIO%d) up=%d dn=%d  %s\n", PIN_PN5180_MISO, miso_up, miso_dn,
           (miso_up == 0 && miso_dn == 0) ? "STUCK LOW (shorted to GND)"
           : (miso_up == 1 && miso_dn == 0) ? "FLOATING (not connected)"
           : (miso_up == 1 && miso_dn == 1) ? "DRIVEN HIGH"
           : "?");
    fflush(stdout);
    gpio_set_level(PIN_PN5180_SCK, 0);
    gpio_set_level(PIN_PN5180_NSS, 1);
    esp_rom_delay_us(200);

    int miso_before = gpio_get_level(PIN_PN5180_MISO);

    /* 读 EEPROM 0x10 两字节：命令 0x05, 地址 0x10 */
    gpio_set_level(PIN_PN5180_NSS, 0);
    esp_rom_delay_us(20);
    uint8_t r1 = pico_bb_xfer(0x05);
    uint8_t r2 = pico_bb_xfer(0x10);
    int busy_mid = gpio_get_level(PIN_PN5180_BUSY);
    uint8_t r3 = pico_bb_xfer(0x00);
    uint8_t r4 = pico_bb_xfer(0x00);
    esp_rom_delay_us(20);
    gpio_set_level(PIN_PN5180_NSS, 1);
    esp_rom_delay_us(2000);
    int busy_after = gpio_get_level(PIN_PN5180_BUSY);

    printf("[DIAG-BB] tx=05,10 rx=%02X %02X %02X %02X  BUSY mid=%d after=%d  MISO idle=%d\n",
           r1, r2, r3, r4, busy_mid, busy_after, miso_before);
    fflush(stdout);

    /* 再试一次：发 RF_STATUS 读命令 (0x04|3, 0x00) —— 期望 BUSY 有反应 */
    gpio_set_level(PIN_PN5180_NSS, 0);
    esp_rom_delay_us(20);
    pico_bb_xfer(0x04 | 0x03);
    pico_bb_xfer(0x00);
    int busy2 = gpio_get_level(PIN_PN5180_BUSY);
    esp_rom_delay_us(20);
    gpio_set_level(PIN_PN5180_NSS, 1);
    esp_rom_delay_us(500);
    printf("[DIAG-BB2] reg-cmd(04 00) -> BUSY=%d (1=befehl accepted)\n", busy2);
    fflush(stdout);
}

/* ===== PICO diag: 恢复引脚配置 ===== */
static void pico_restore_pins(void) {
    gpio_config_t ic = { .pin_bit_mask = (1ULL << PIN_PN5180_BUSY),
                         .mode = GPIO_MODE_INPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE };
    gpio_config(&ic);
    gpio_config_t oc = { .pin_bit_mask = (1ULL << PIN_PN5180_NSS) | (1ULL << PIN_PN5180_RST),
                         .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&oc);
    gpio_set_level(PIN_PN5180_NSS, 1);
    gpio_set_level(PIN_PN5180_RST, 1);
}

/* ===== PICO diag: 供外部周期性调用 ===== */
void pn5180_diag_report(void) {
    pico_probe_pin(PIN_PN5180_BUSY, "BUSY");
    pico_probe_pin(PIN_PN5180_RST,  "RST");
    pico_probe_pin(PIN_PN5180_NSS,  "CS");
    pico_restore_pins();

    uint8_t ver[2] = {0, 0};
    bool ok = pn5180_read_eeprom(0x10, ver, 2);
    uint32_t st = 0;
    bool ok2 = pn5180_read_register(REG_SYSTEM_STATUS, &st);
    printf("[DIAG-T] eeprom_ok=%d ver=%u.%u sysstat_ok=%d val=0x%08X BUSY=%d\n",
           (int)ok, ver[1], ver[0], (int)ok2, (unsigned)st,
           gpio_get_level(PIN_PN5180_BUSY));
    fflush(stdout);
}

bool pn5180_hal_init(void) {
    /* PICO: 允许重复调用（bit-bang 用完要抢回 SPI 引脚，先释放旧总线） */
    if (s_spi_dev) {
        spi_bus_remove_device(s_spi_dev);
        s_spi_dev = NULL;
        spi_bus_free(SPI2_HOST);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << PIN_PN5180_NSS) | (1ULL << PIN_PN5180_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&out_conf);
    gpio_set_level(PIN_PN5180_NSS, 1);
    gpio_set_level(PIN_PN5180_RST, 1);

    gpio_config_t in_conf = {
        .pin_bit_mask = (1ULL << PIN_PN5180_BUSY),
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    gpio_config(&in_conf);

    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_PN5180_MISO,
        .mosi_io_num = PIN_PN5180_MOSI,
        .sclk_io_num = PIN_PN5180_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 1024,
    };
    spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 400000,   /* PICO: 7MHz -> 400kHz (long dupont wires) */
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 7,
    };
    spi_bus_add_device(SPI2_HOST, &devcfg, &s_spi_dev);

    /* ===== PICO diag: 引脚电气自检（必须放在 SPI 初始化之后再测，测完恢复） ===== */
    pico_probe_pin(PIN_PN5180_BUSY, "BUSY");
    pico_probe_pin(PIN_PN5180_RST,  "RST");
    pico_probe_pin(PIN_PN5180_NSS,  "CS");
    /* 恢复 BUSY 下拉输入 / CS+RST 输出 */
    {
        gpio_config_t ic = { .pin_bit_mask = (1ULL << PIN_PN5180_BUSY),
                             .mode = GPIO_MODE_INPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE };
        gpio_config(&ic);
        gpio_config_t oc = { .pin_bit_mask = (1ULL << PIN_PN5180_NSS) | (1ULL << PIN_PN5180_RST),
                             .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
        gpio_config(&oc);
        gpio_set_level(PIN_PN5180_NSS, 1);
        gpio_set_level(PIN_PN5180_RST, 1);
    }

    // Hardware Reset
    gpio_set_level(PIN_PN5180_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_PN5180_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    /* ===== PICO: 多速率自动回退 400k -> 100k -> 50k -> 25k ===== */
    static const int speeds[] = {400000, 100000, 50000, 25000};
    uint8_t prod_ver[2] = {0};
    for (int i = 0; i < 4; i++) {
        if (i > 0) {
            spi_bus_remove_device(s_spi_dev);
            devcfg.clock_speed_hz = speeds[i];
            if (spi_bus_add_device(SPI2_HOST, &devcfg, &s_spi_dev) != ESP_OK) {
                printf("[DIAG] add device @%dHz FAILED\n", speeds[i]);
                continue;
            }
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        prod_ver[0] = 0; prod_ver[1] = 0;
        uint32_t st = 0;
        bool ok = pn5180_read_eeprom(0x10, prod_ver, 2);
        bool ok2 = pn5180_read_register(REG_SYSTEM_STATUS, &st);
        printf("[DIAG] spi=%dHz  eeprom_ok=%d  ver=%u.%u  sysstat_ok=%d val=0x%08X  BUSY=%d\n",
               speeds[i], (int)ok, prod_ver[1], prod_ver[0], (int)ok2, (unsigned)st,
               gpio_get_level(PIN_PN5180_BUSY));
        if (ok && (prod_ver[0] || prod_ver[1])) break;
    }

    uint32_t irq = 0;
    int64_t start = esp_timer_get_time();
    while ((esp_timer_get_time() - start) < 800000) {
        if (pn5180_read_register(REG_IRQ_STATUS, &irq) && (irq & IRQ_IDLE)) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    printf("[DIAG] IRQ_STATUS=0x%08X\n", (unsigned)irq);

    printf("[PN5180 HAL] Firmware Version: %u.%u\n", prod_ver[1], prod_ver[0]);

    pn5180_write_register(REG_IRQ_CLEAR, 0xFFFFFFFFUL);
    pn5180_load_rf_config(0x00, 0x80);

    return pn5180_rf_field_on();
}