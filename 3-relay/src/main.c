// ========================================================================
// TỔNG QUAN: chương trình chính của RELAY (STM32 Blue Pill)
// Relay nối dài tầm LoRa: nhận khung từ bo ngực, kiểm tra, rồi phát lại cho gateway.
// Logic chọn gửi gì nằm ở relay_core.c; file này lo phần cứng:
// xung nhịp, SPI tới Ra-02, UART in log, watchdog, vòng lặp nhận/phát.
// ========================================================================
#include "lora_sx1276.h"
#include "relay_core.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define NSS_PORT GPIOB
#define NSS_PIN GPIO_PIN_0
#define DIO0_PIN GPIO_PIN_1
#define RST_PIN GPIO_PIN_10
#define ACT_LED_PIN GPIO_PIN_9
#define TX_TIMEOUT_MS 100U
#define FAILED_AIRTIME_MS 100U   /* tính đủ hạn chờ nếu có thể đã bắt đầu phát */

SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart1;
static IWDG_HandleTypeDef watchdog;
static lora_sx1276 radio;
static relay_state relay;
static bool healthy, transmitting;
static uint32_t tx_start, retry_ms, check_ms, led_until, status_ms, crc_errors, uart_drops;
static uint8_t tx_length;
static char uart_line[200];

void SysTick_Handler(void) { HAL_IncTick(); }
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&huart1); }

/* In gỡ lỗi không chặn: dòng mới bị bỏ (và đếm) khi dòng trước vẫn đang gửi. */
static void debug_log(const char *format, ...) {
    if (huart1.gState != HAL_UART_STATE_READY) { ++uart_drops; return; }
    va_list args;
    va_start(args, format);
    int n = vsnprintf(uart_line, sizeof(uart_line), format, args);
    va_end(args);
    if (n <= 0) return;
    if ((size_t)n >= sizeof(uart_line)) n = sizeof(uart_line) - 1;
    if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)uart_line, (uint16_t)n) != HAL_OK) ++uart_drops;
}

static void gpio(GPIO_TypeDef *port, uint16_t pins, uint32_t mode) {
    GPIO_InitTypeDef init = {0};
    init.Pin = pins; init.Mode = mode; init.Pull = GPIO_NOPULL; init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port, &init);
}

static void clock_init(void) {
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE; osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON; osc.PLL.PLLSource = RCC_PLLSOURCE_HSE; osc.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&osc) == HAL_OK) {
        RCC_ClkInitTypeDef clk = {0};
        clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
        clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
        clk.APB1CLKDivider = RCC_HCLK_DIV2; clk.APB2CLKDivider = RCC_HCLK_DIV1;
        (void)HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2);
    }
    /* Không có thạch anh 8 MHz thì dùng tiếp xung HSI sau reset (giống node). */
    SystemCoreClockUpdate();
}

// ► Khởi tạo bo: xung nhịp 72 MHz (thạch anh ngoài, lỗi thì dùng dao động trong), SPI1, UART1 để in log.
static void relay_board_init(void) {
    HAL_Init(); clock_init();
    __HAL_RCC_AFIO_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();   /* giữ SWD cho ST-Link */
    HAL_GPIO_WritePin(NSS_PORT, NSS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, RST_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, ACT_LED_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    gpio(GPIOB, NSS_PIN | RST_PIN | ACT_LED_PIN, GPIO_MODE_OUTPUT_PP);
    gpio(GPIOC, GPIO_PIN_13, GPIO_MODE_OUTPUT_PP);
    gpio(GPIOB, DIO0_PIN, GPIO_MODE_INPUT);

    __HAL_RCC_SPI1_CLK_ENABLE();
    gpio(GPIOA, GPIO_PIN_5 | GPIO_PIN_7, GPIO_MODE_AF_PP);
    gpio(GPIOA, GPIO_PIN_6, GPIO_MODE_INPUT);
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER; hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT; hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE; hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB; hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE; hspi1.Init.CRCPolynomial = 7;
    (void)HAL_SPI_Init(&hspi1);

    __HAL_RCC_USART1_CLK_ENABLE();
    gpio(GPIOA, GPIO_PIN_9, GPIO_MODE_AF_PP);
    huart1.Instance = USART1; huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B; huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE; huart1.Init.Mode = UART_MODE_TX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE; huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    (void)HAL_UART_Init(&huart1);
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0); HAL_NVIC_EnableIRQ(USART1_IRQn);
}

// ► Đưa Ra-02 về chế độ nghe liên tục.
static void start_receive(void) {
    lora_mode_standby(&radio);
    lora_clear_interrupt_tx_done(&radio);
    lora_clear_interrupt_rx_all(&radio);
    lora_enable_interrupt_rx_done(&radio);
    lora_mode_receive_continuous(&radio);
}

// ► Reset module LoRa và cấu hình đúng bộ thông số như bo ngực (433,92 MHz, SF7, BW500, sync 0x12).
static bool radio_init(void) {
    HAL_GPIO_WritePin(GPIOB, RST_PIN, GPIO_PIN_RESET); HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, RST_PIN, GPIO_PIN_SET); HAL_Delay(6);
    lora_io_failed = false;
    uint8_t status = lora_init_ex(&radio, &hspi1, NSS_PORT, NSS_PIN, 433920000ULL,
                                  7, LORA_BANDWIDTH_500_KHZ, 7, LORA_PA_OUTPUT_PA_BOOST);
    if (status != LORA_OK || lora_io_failed) return false;
    lora_set_crc(&radio, 1); lora_set_explicit_header_mode(&radio); lora_set_sync_word(&radio, 0x12);
    start_receive();
    return !lora_io_failed;
}

static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// ★★★ KHU R1: RELAY NHẬN LoRa ★★★
// Nhận gói từ bo ngực, kiểm CRC, bỏ gói trùng.
// ► Có gói mới thì đọc ra và đưa cho relay_receive() kiểm tra, lọc trùng, xếp hàng.
static void poll_receive(uint32_t now) {
    if (!lora_is_packet_available(&radio)) return;
    uint8_t buffer[80], error = LORA_OK;
    uint8_t length = lora_receive_packet(&radio, buffer, sizeof(buffer), &error);
    if (lora_io_failed) { healthy = false; retry_ms = now; return; }
    if (error != LORA_OK) { ++crc_errors; return; }
    int rssi = lora_packet_rssi(&radio), snr = lora_packet_snr(&radio);
    enum relay_verdict v = relay_receive(&relay, buffer, length, now);
    static const char *const names[] = {"queued", "duplicate", "invalid", "event_full"};
    debug_log("RX len=%u type=%u node=%u seq=%lu rssi=%d snr=%d -> %s\r\n", length,
              length >= 2U ? buffer[1] : 0U, length >= 4U ? (unsigned)(buffer[2] | buffer[3] << 8) : 0U,
              (unsigned long)(length >= 12U ? get32(buffer + 8) : 0U), rssi, snr, names[v]);
}

// ► Phát xong (hoặc lỗi): báo relay_sent() để tính thời gian nghỉ, rồi quay lại nghe.
static void finish_tx(uint32_t now, bool ok) {
    uint32_t airtime = ok ? now - tx_start : FAILED_AIRTIME_MS;
    relay_sent(&relay, now, airtime, tx_length);
    transmitting = false;
    if (ok) {
        start_receive();
        if (lora_io_failed) { healthy = false; retry_ms = now; }
    } else {
        lora_mode_standby(&radio);
        healthy = false; retry_ms = now;
    }
    debug_log("TX len=%u airtime=%lums %s, next TX after %lums\r\n", tx_length, (unsigned long)airtime,
              ok ? "ok" : "FAILED", (unsigned long)(relay.eligible_ms - now));
}

// ★★★ KHU R2: RELAY PHÁT LẠI ★★★
// Phát lại gói để kéo dài tầm xa. Gateway nhận ở KHU G1.
// ► Hết giờ nghỉ và có khung chờ (relay_next) thì phát; quá 100 ms chưa xong coi là lỗi.
static void service_tx(uint32_t now) {
    if (transmitting) {
        bool done = HAL_GPIO_ReadPin(GPIOB, DIO0_PIN) == GPIO_PIN_SET || lora_tx_done(&radio);
        if (done && !lora_io_failed) finish_tx(now, true);
        else if (now - tx_start >= TX_TIMEOUT_MS) finish_tx(now, false);
        return;
    }
    relay_tx tx;
    if (!relay_next(&relay, now, &tx)) return;
    lora_io_failed = false;
    lora_enable_interrupt_tx_done(&radio);
    tx_length = tx.length; tx_start = now; transmitting = true;
    if (lora_send_packet(&radio, tx.bytes, tx.length) != LORA_OK || lora_io_failed) {
        finish_tx(now, false);
        return;
    }
    led_until = now + 60U;
}

static void feedback(uint32_t now) {
    HAL_GPIO_WritePin(GPIOB, ACT_LED_PIN, (int32_t)(led_until - now) > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    bool on = healthy ? now % 2000U < 80U : now % 500U < 100U;   /* chớp chậm = bình thường, nháy nhanh = lỗi radio */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

// ► Vòng lặp chính: nuôi watchdog (~2 s, treo thì tự reset), nhận, phát, nháy LED.
//   Lỗi radio thì khởi tạo lại sau 1 s; mỗi 5 s đọc mã phiên bản chip để chắc Ra-02 còn sống;
//   mỗi 10 s in dòng STAT.
int main(void) {
    relay_board_init();
    uint32_t now = HAL_GetTick();
    relay_init(&relay, now);
    healthy = radio_init();
    retry_ms = check_ms = status_ms = now;
    debug_log("SafeWear relay start, radio %s\r\n", healthy ? "ready" : "NOT FOUND");
    watchdog.Instance = IWDG; watchdog.Init.Prescaler = IWDG_PRESCALER_64; watchdog.Init.Reload = 1249U;  /* ~2 s */
    (void)HAL_IWDG_Init(&watchdog);

    for (;;) {
        now = HAL_GetTick();
        (void)HAL_IWDG_Refresh(&watchdog);
        if (!healthy) {
            if (transmitting) { relay_sent(&relay, now, FAILED_AIRTIME_MS, tx_length); transmitting = false; }
            if (now - retry_ms >= 1000U) {
                retry_ms = now;
                healthy = radio_init();
                debug_log("radio re-init %s\r\n", healthy ? "ok" : "failed");
            }
        } else {
            if (!transmitting) poll_receive(now);
            if (healthy) service_tx(now);
            /* Phát hiện mất SPI hoặc radio bị reset lúc rảnh: RegVersion phải đọc ra 0x12. */
            if (healthy && !transmitting && now - check_ms >= 5000U) {
                check_ms = now;
                lora_io_failed = false;
                if (lora_version(&radio) != 0x12U || lora_io_failed) { healthy = false; retry_ms = now; }
            }
        }
        if (now - status_ms >= 10000U) {
            status_ms = now;
            debug_log("STAT radio=%s rx=%lu bad=%lu crc=%lu dup=%lu fwd=%lu ev_drop=%lu tel_drop=%lu expired=%lu log_drop=%lu\r\n",
                      healthy ? "ok" : "fault", (unsigned long)relay.rx_valid, (unsigned long)relay.rx_invalid,
                      (unsigned long)crc_errors, (unsigned long)relay.duplicates, (unsigned long)relay.forwarded,
                      (unsigned long)relay.event_drops, (unsigned long)relay.telemetry_drops,
                      (unsigned long)relay.expired, (unsigned long)uart_drops);
        }
        feedback(now);
    }
}
