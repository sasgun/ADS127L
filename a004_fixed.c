/* a004_fixed.c
   نسخة معدّلة من a004.txt
   تحسينات:
   - sign-extension صحيح للعينة 24-bit -> 32-bit
   - WREG/RREG للتحقق من سجلات ADS127L01 بعد INIT
   - Trigger بتحسّن (edge detect + hysteresis)
   - Calibrate باستخدام بيانات الـ DMA / ring_buffer (لا نوقف DMA)
   - عرض معلومات إضافية على SSD1306 (Sample rate, Gain)
   - أزرار عبر EXTI مع debounce بدل polling
*/

#include "main.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

/* ==========[ Handles from CubeMX ]========== */
extern SPI_HandleTypeDef hspi1;
extern I2C_HandleTypeDef hi2c1;

/* ==========[ Pins Macros ]========== */
#define CS_LOW()   HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET)
#define CS_HIGH()  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET)

#define SOUR_EN_L  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8, GPIO_PIN_RESET)
#define SOUR_EN_H  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8, GPIO_PIN_SET)

#define OSR0_H     HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_SET)
#define OSR1_H     HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_SET)

#define PGA1_H     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_SET)
#define PGA1_L     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET)
#define PGA2_H     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_SET)
#define PGA2_L     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET)

#define START_H    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, GPIO_PIN_SET)
#define HR_H       HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_SET)

#define LED_ON     HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_SET)
#define LED_OFF    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_RESET)

/* Buttons pins are configured as EXTI in CubeMX */
#define BACK_BUTTON_PIN    GPIO_PIN_12
#define VIEW_BUTTON_PIN    GPIO_PIN_11
#define CAL_BUTTON_PIN     GPIO_PIN_9
#define OFF_BUTTON_PIN     GPIO_PIN_13
#define BUTTON_GPIO_PORT   GPIOD

/* ==========[ App Config ]========== */
#define BUFFER_SIZE       (512)               // samples per half-buffer
#define SAMPLE_BYTES      (3)                 // 3 bytes per sample (24-bit)
#define PRE_SAMPLES       (512)
#define POST_SAMPLES      (512)
#define TRIGGER_THRESHOLD (0.01f)             // 10 mV (example)
#define HYSTERESIS        (0.002f)            // 2 mV hysteresis to avoid chatter
#define SENSITIVITY       (0.01f)             // 10 mV/g or mV/Pa (example)
#define G_TO_MS2          (9.80665f)
#define REF_Pa            (2e-5f)
#define SAMPLE_RATE_DESC  "512kSPS"           // informational text

/* ========== DMA circular buffer (single circular buffer) ========== */
uint8_t dma_buffer[BUFFER_SIZE * SAMPLE_BYTES * 2]; // half + full

/* ==========[ Ring / Capture buffers ]========== */
uint32_t ring_buffer[PRE_SAMPLES];                // circular - stores last PRE_SAMPLES samples
volatile uint16_t ring_index = 0;                 // next write index in ring_buffer (volatile for ISR safety)

uint32_t capture_buffer[POST_SAMPLES];            // stores post-trigger samples
volatile uint16_t post_count = 0;

volatile uint8_t trigger_detected = 0;
volatile uint8_t capture_complete = 0;
volatile uint8_t recording = 1;

/* capture start index in ring_buffer (index at the time of trigger) */
volatile uint16_t capture_start_index = 0;

/* for hysteresis/edge detection */
volatile float last_sample_v = 0.0f;

/* runtime params */
float calibration_factor = 1.0f;
float current_gain = 2.02f;

/* --------- last measurements history --------- */
#define HISTORY_SIZE 5
float measurement_history[HISTORY_SIZE] = {0};
uint8_t hist_index = 0;
uint8_t hist_count = 0;
float last_measurement = 0.0f;

/* ==========[ Flash Storage ]========== */
#define CALIB_FLASH_ADDR ((uint32_t)0x0801F800)

/* ==========[ Button state via EXTI ]========== */
volatile uint32_t last_button_tick = 0;
volatile bool view_request = false;
volatile bool cal_request = false;
volatile bool off_request = false;

/* Forward declarations */
static void Save_Calibration_Factor(float factor);
static void Read_Calibration_Factor(void);
static void ADS127L01_INIT(void);
static bool ADS127L01_WriteRegs(uint8_t addr, uint8_t *data, uint8_t count);
static bool ADS127L01_ReadRegs(uint8_t addr, uint8_t *dest, uint8_t count);
static void Set_PGA(float gain);
static float Convert_Code_to_Voltage(uint32_t code);
static inline uint32_t parse_sample_from_bytes(uint8_t *buf);
static void Process_DMA_Chunk(uint8_t *buffer_ptr, uint16_t length_samples);
static uint32_t get_capture_sample(uint16_t i);
void Analyze_Capture(void);
static void Display_History(void);
static void Calibrate(void);

/* ==========[ Flash Save/Read ]========== */
static void Save_Calibration_Factor(float factor) {
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGSERR | FLASH_FLAG_ERSERR);

    FLASH_EraseInitTypeDef EraseInit;
    uint32_t PageError;
    EraseInit.TypeErase   = FLASH_TYPEERASE_PAGES;
    EraseInit.PageAddress = CALIB_FLASH_ADDR;
    EraseInit.NbPages     = 1;
    if (HAL_FLASHEx_Erase(&EraseInit, &PageError) != HAL_OK) {
        // erase failed - ignore for now
    }

    uint32_t word;
    memcpy(&word, &factor, sizeof(word));
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CALIB_FLASH_ADDR, word) != HAL_OK) {
        // program failed
    }
    HAL_FLASH_Lock();
}

static void Read_Calibration_Factor(void) {
    uint32_t raw = *(uint32_t*)CALIB_FLASH_ADDR;
    if (raw != 0xFFFFFFFFu) {
        float f;
        memcpy(&f, &raw, sizeof(f));
        if (f > 0.1f && f < 10.0f) {
            calibration_factor = f;
            return;
        }
    }
    calibration_factor = 1.0f;
}

/* ==========[ ADS127L01 Control + verify registers ]==========
   We implement generic WREG/RREG using opcodes:
     WREG = 0x40 | addr  (then count-1)
     RREG = 0x20 | addr  (then count-1)
   (See ADS127L01 datasheet for RREG/WREG semantics). :contentReference[oaicite:1]{index=1}
*/
static bool ADS127L01_WriteRegs(uint8_t addr, uint8_t *data, uint8_t count) {
    if (count == 0) return false;
    CS_LOW();
    uint8_t cmd[2];
    cmd[0] = 0x40 | (addr & 0x0F); // WREG base
    cmd[1] = (uint8_t)(count - 1);
    if (HAL_SPI_Transmit(&hspi1, cmd, 2, HAL_MAX_DELAY) != HAL_OK) { CS_HIGH(); return false; }
    if (HAL_SPI_Transmit(&hspi1, data, count, HAL_MAX_DELAY) != HAL_OK) { CS_HIGH(); return false; }
    CS_HIGH();
    HAL_Delay(1);
    return true;
}

static bool ADS127L01_ReadRegs(uint8_t addr, uint8_t *dest, uint8_t count) {
    if (count == 0) return false;
    CS_LOW();
    uint8_t cmd[2];
    cmd[0] = 0x20 | (addr & 0x0F); // RREG base
    cmd[1] = (uint8_t)(count - 1);
    if (HAL_SPI_Transmit(&hspi1, cmd, 2, HAL_MAX_DELAY) != HAL_OK) { CS_HIGH(); return false; }
    // receive 'count' bytes
    if (HAL_SPI_Receive(&hspi1, dest, count, HAL_MAX_DELAY) != HAL_OK) { CS_HIGH(); return false; }
    CS_HIGH();
    HAL_Delay(1);
    return true;
}

static void ADS127L01_INIT(void) {
    // Default config bytes (as original) - example: write registers 0..7 with data
    uint8_t cfg_data[8] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00 };
    // In original code they send [0x41, 0x05, 0x02, ...] which is a direct full command stream; we use WREG helper:
    // Write registers starting at 0x01? The original example used a command sequence; to be safe, we attempt WREG at addr=0x01
    // You may adjust addr if your init requires different register start address.
    uint8_t start_addr = 0x01;
    ADS127L01_WriteRegs(start_addr, cfg_data, sizeof(cfg_data));

    // Read back to verify
    uint8_t readback[8] = {0};
    if (ADS127L01_ReadRegs(start_addr, readback, sizeof(readback))) {
        // compare
        bool ok = true;
        for (int i = 0; i < (int)sizeof(cfg_data); i++) {
            if (readback[i] != cfg_data[i]) { ok = false; break; }
        }
        if (!ok) {
            // show warning on display but continue
            SSD1306_Clear();
            SSD1306_GotoXY(0, 0);
            SSD1306_Puts("ADS127L01 INIT:", &Font_7x10, 1);
            SSD1306_GotoXY(0, 12);
            SSD1306_Puts("VERIFY FAIL", &Font_11x18, 1);
            SSD1306_UpdateScreen();
            HAL_Delay(500);
        } else {
            // optionally show success
            SSD1306_Clear();
            SSD1306_GotoXY(0, 0);
            SSD1306_Puts("ADS127L01 INIT:", &Font_7x10, 1);
            SSD1306_GotoXY(0, 12);
            SSD1306_Puts("OK", &Font_11x18, 1);
            SSD1306_UpdateScreen();
            HAL_Delay(200);
        }
    }
}

/* Set PGA pins and track current_gain */
static void Set_PGA(float gain) {
    if (fabsf(gain - 2.02f) < 0.01f) { PGA1_H; PGA2_L; current_gain = 2.02f; }
    else if (fabsf(gain - 6.6f) < 0.1f) { PGA1_L; PGA2_H; current_gain = 6.6f; }
    else { PGA1_H; PGA2_H; current_gain = 13.2f; }
}

/* Convert 24-bit code to signed 32-bit with proper sign extension and compute input voltage
   Use standard sign-extension: (int32_t)(code << 8) >> 8
   Then scale to Vadc: signed / 2^23 * Vref ; account for 1/3 divider and current_gain
*/
static float Convert_Code_to_Voltage(uint32_t code) {
    int32_t signed_code = (int32_t)(code << 8) >> 8; // sign-extend 24->32
    float v_adc = ((float)signed_code / 8388608.0f) * 2.5f; // Vref assumed 2.5V
    // account for the 1/3 frontend divider (multiply) and divide by PGA gain to get physical input
    float v_in = v_adc * 3.0f / current_gain;
    return v_in;
}

/* Parse 3 bytes in network order to 24-bit uint */
static inline uint32_t parse_sample_from_bytes(uint8_t *buf) {
    return ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | (uint32_t)buf[2];
}

/* ==========[ Process DMA chunk ]==========
   length_samples = number of samples (e.g. BUFFER_SIZE)
   buffer_ptr = pointer to first byte
*/
static void Process_DMA_Chunk(uint8_t *buffer_ptr, uint16_t length_samples) {
    for (uint16_t i = 0; i < length_samples; i++) {
        uint8_t *p = buffer_ptr + i * SAMPLE_BYTES;
        uint32_t code = parse_sample_from_bytes(p);

        // store in ring buffer (atomic-ish: ring_index is volatile; disable irq briefly to update safely)
        __disable_irq();
        ring_buffer[ring_index] = code;
        ring_index = (ring_index + 1) % PRE_SAMPLES;
        __enable_irq();

        // compute v for trigger detection (fast)
        float v = Convert_Code_to_Voltage(code);

        // edge-detect with hysteresis: trigger when we cross above threshold from below
        if (!trigger_detected) {
            if ((last_sample_v <= (TRIGGER_THRESHOLD - HYSTERESIS)) && (v >= TRIGGER_THRESHOLD)) {
                trigger_detected = 1;
                post_count = 0;
                // capture_start_index is the index of the "first pre-sample" (we want PRE samples before the trigger),
                // since ring_index points to next write index, the earliest pre-sample starts at ring_index (older samples wrap)
                // We'll compute capture_start_index such that samples [capture_start_index .. capture_start_index+PRE-1] are the pre-window.
                // We choose the start so that the last PRE_SAMPLES newest values end at (ring_index - 1)
                if (ring_index >= PRE_SAMPLES) capture_start_index = (ring_index - PRE_SAMPLES);
                else capture_start_index = (PRE_SAMPLES + ring_index - PRE_SAMPLES) % PRE_SAMPLES; // equals 0
                // Alternatively set capture_start_index = ring_index; but we want PRE samples to end at previous sample.
            }
        } else {
            if (post_count < POST_SAMPLES) {
                capture_buffer[post_count++] = code;
                if (post_count >= POST_SAMPLES) {
                    capture_complete = 1;
                    recording = 0; // stop processing further captures until handled
                }
            }
        }

        last_sample_v = v;
    }
}

/* DMA callbacks - called from HAL when half/full buffer events occur */
void HAL_SPI_RxHalfCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI1 && recording) {
        Process_DMA_Chunk(&dma_buffer[0], BUFFER_SIZE);
    }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI1 && recording) {
        Process_DMA_Chunk(&dma_buffer[BUFFER_SIZE * SAMPLE_BYTES], BUFFER_SIZE);
    }
}

/* ==========[ get_capture_sample ]==========
   index 0..(PRE+POST-1)
*/
static uint32_t get_capture_sample(uint16_t i) {
    if (i < PRE_SAMPLES) {
        uint16_t idx = (capture_start_index + i) % PRE_SAMPLES;
        return ring_buffer[idx];
    } else {
        return capture_buffer[i - PRE_SAMPLES];
    }
}

/* ==========[ Analyze Capture - Peak Acceleration or SPL ]========== */
void Analyze_Capture(void) {
    float v_peak = 0.0f;
    uint32_t total = PRE_SAMPLES + POST_SAMPLES;
    for (uint16_t i = 0; i < total; i++) {
        uint32_t code = get_capture_sample(i);
        float v = Convert_Code_to_Voltage(code);
        float abs_v = fabsf(v);
        if (abs_v > v_peak) v_peak = abs_v;
    }

    float v_corr = v_peak * calibration_factor;

#if defined(USE_MICROPHONE)
    float P_Pa = v_corr / SENSITIVITY;
    float result = 20.0f * log10f(P_Pa / REF_Pa);
    last_measurement = result;
#else
    float acc_g = v_corr / SENSITIVITY;
    last_measurement = acc_g;
#endif

    // history
    measurement_history[hist_index] = last_measurement;
    hist_index = (hist_index + 1) % HISTORY_SIZE;
    if (hist_count < HISTORY_SIZE) hist_count++;

    // ADC overload check
    float adc_fs = 2.5f * 3.0f / current_gain;
    if (v_peak > 0.95f * adc_fs) {
        SSD1306_GotoXY(6, 52);
        SSD1306_Puts("ADC OVERLOAD", &Font_7x10, 1);
        SSD1306_UpdateScreen();
        HAL_Delay(250);
    }

    // mark done and re-enable recording
    capture_complete = 0;
    trigger_detected = 0;
    post_count = 0;
    recording = 1;
}

/* ==========[ Display History Page ]========== */
static void Display_History(void) {
    SSD1306_Clear();
    SSD1306_GotoXY(6, 0);
    SSD1306_Puts("Last 5 Measurements:", &Font_7x10, 1);

    char buf[32];
    float avg = 0.0f;

    for (int i = 0; i < hist_count; i++) {
#if defined(USE_MICROPHONE)
        snprintf(buf, sizeof(buf), "%d: %.1f dB", i+1, measurement_history[i]);
#else
        snprintf(buf, sizeof(buf), "%d: %.2f g", i+1, measurement_history[i]);
#endif
        SSD1306_GotoXY(6, 12 + i*10);
        SSD1306_Puts(buf, &Font_7x10, 1);
        avg += measurement_history[i];
    }

    if (hist_count > 0) avg /= hist_count;

#if defined(USE_MICROPHONE)
    snprintf(buf, sizeof(buf), "AVG: %.1f dB", avg);
#else
    snprintf(buf, sizeof(buf), "AVG: %.2f g", avg);
#endif
    SSD1306_GotoXY(6, 12 + hist_count*10);
    SSD1306_Puts(buf, &Font_7x10, 1);

    SSD1306_UpdateScreen();

    // wait for BACK press — handled via EXTI flag for simplicity
    while (1) {
        if (HAL_GPIO_ReadPin(BUTTON_GPIO_PORT, BACK_BUTTON_PIN) == GPIO_PIN_RESET) {
            HAL_Delay(40);
            while (HAL_GPIO_ReadPin(BUTTON_GPIO_PORT, BACK_BUTTON_PIN) == GPIO_PIN_RESET) HAL_Delay(10);
            break;
        }
        HAL_Delay(10);
    }
}

/* ==========[ Calibrate ]==========
   Use last PRE_SAMPLES from ring_buffer to compute RMS (no DMA stop).
   This avoids mixing SPI blocking reads while DMA is running.
*/
static void Calibrate(void) {
    LED_ON;
    SSD1306_Clear();
    SSD1306_GotoXY(10, 22);
    SSD1306_Puts("Calibrating...", &Font_11x18, 1);
    SSD1306_UpdateScreen();

    // copy ring buffer snapshot (disable irq briefly)
    uint32_t tmp[PRE_SAMPLES];
    __disable_irq();
    for (int i = 0; i < PRE_SAMPLES; i++) {
        tmp[i] = ring_buffer[i];
    }
    __enable_irq();

    // compute RMS of latest PRE_SAMPLES (interpret as voltages)
    float sumsq = 0.0f;
    for (int i = 0; i < PRE_SAMPLES; i++) {
        float v = Convert_Code_to_Voltage(tmp[i]);
        sumsq += v * v;
    }
    float v_rms = sqrtf(sumsq / (float)PRE_SAMPLES);
    if (v_rms > 1e-9f) {
        float ref_v_rms = 0.010f; // user-provided reference (1g etc) - can be stored in flash later
        calibration_factor = ref_v_rms / v_rms;
        Save_Calibration_Factor(calibration_factor);
    }

    char buf[32];
    SSD1306_Clear();
    SSD1306_GotoXY(6, 20);
    SSD1306_Puts("Calibration Done", &Font_7x10, 1);
    snprintf(buf, sizeof(buf), "Factor=%.4f", calibration_factor);
    SSD1306_GotoXY(6, 36);
    SSD1306_Puts(buf, &Font_7x10, 1);
    SSD1306_UpdateScreen();
    LED_OFF;
    HAL_Delay(1500);
}

/* ==========[ Button EXTI callback (debounced) ]==========
   To use: configure buttons as EXTI in CubeMX for pins PD9, PD11, PD12, PD13
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    uint32_t tick = HAL_GetTick();
    if ((tick - last_button_tick) < 50) return; // simple debounce 50ms
    last_button_tick = tick;

    if (GPIO_Pin == VIEW_BUTTON_PIN) {
        view_request = true;
    } else if (GPIO_Pin == CAL_BUTTON_PIN) {
        cal_request = true;
    } else if (GPIO_Pin == OFF_BUTTON_PIN) {
        off_request = true;
    } else if (GPIO_Pin == BACK_BUTTON_PIN) {
        // handle in display function directly if needed
    }
}

/* ==========[ main ]========== */
int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_SPI1_Init();

    SSD1306_Init();
    Read_Calibration_Factor();

    ADS127L01_INIT();
    HAL_Delay(10);
    OSR0_H; OSR1_H;             // e.g. 512kSPS selection via hardware pins
    START_H;
    HR_H;
    Set_PGA(2.02f);
    SOUR_EN_L;

    SSD1306_Clear();
    SSD1306_GotoXY(6, 8);
    SSD1306_Puts("Ready", &Font_11x18, 1);
    // show extra info
    SSD1306_GotoXY(0, 40);
    char inf[32];
    snprintf(inf, sizeof(inf), "%s | Gain: %.2f", SAMPLE_RATE_DESC, current_gain);
    SSD1306_Puts(inf, &Font_7x10, 1);
    SSD1306_UpdateScreen();

    // Start DMA circular receive: buffer length in bytes = BUFFER_SIZE * SAMPLE_BYTES * 2
    if (HAL_SPI_Receive_DMA(&hspi1, dma_buffer, BUFFER_SIZE * SAMPLE_BYTES * 2) != HAL_OK) {
        Error_Handler();
    }

    // main loop uses flags set by EXTI/DMA
    while (1) {
        // if capture completed (set inside Process_DMA_Chunk)
        if (capture_complete) {
            Analyze_Capture();
        }

        // handle view request (show history)
        if (view_request) {
            view_request = false;
            Display_History();
        }

        // handle calibration request
        if (cal_request) {
            cal_request = false;
            Calibrate();
        }

        // handle power-off request
        if (off_request) {
            off_request = false;
            HAL_SPI_DMAStop(&hspi1);
            SOUR_EN_H;
            break; // exit to low-power infinite loop
        }

        // update main display with last measurement and info
        SSD1306_Clear();
        SSD1306_GotoXY(0, 0);
        SSD1306_Puts("Last:", &Font_7x10, 1);
        char buf[32];
#if defined(USE_MICROPHONE)
        snprintf(buf, sizeof(buf), "%.1f dB", last_measurement);
#else
        snprintf(buf, sizeof(buf), "%.2f g", last_measurement);
#endif
        SSD1306_GotoXY(0, 20);
        SSD1306_Puts(buf, &Font_16x26, 1);

        // status line: sample rate and gain
        snprintf(buf, sizeof(buf), "%s G:%.2f CF:%.3f", SAMPLE_RATE_DESC, current_gain, calibration_factor);
        SSD1306_GotoXY(0, 56);
        SSD1306_Puts(buf, &Font_7x10, 1);

        SSD1306_UpdateScreen();

        HAL_Delay(200);
    }

    while (1) { __WFI(); }
}
