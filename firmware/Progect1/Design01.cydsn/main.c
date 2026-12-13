#include "project.h"
#include <stdio.h>
#include <stdbool.h>

/* Кількість відліків на один період сигналу */
#define TABLE_SIZE 64u

/* Періоди таймера для BUS_CLK = 24 МГц:
 * f_sample = 24,000,000 / (Period + 1)
 * f_signal = f_sample / TABLE_SIZE
 */
#define TIMER_PERIOD_LOW   3749u  /* 24 МГц / 3750 = 6400 Гц -> сигнал 100 Гц (T = 10 мс) */
#define TIMER_PERIOD_HIGH  749u   /* 24 МГц / 750  = 32000 Гц -> сигнал 500 Гц (T = 2 мс) */

/* Таблиця 1: Синусоїда (64 відліки, діапазон 0..255, середня точка 128) */
static const uint8_t wave_sine[TABLE_SIZE] = {
    128, 140, 152, 165, 176, 188, 198, 208,
    218, 226, 234, 240, 245, 250, 253, 254,
    255, 254, 253, 250, 245, 240, 234, 226,
    218, 208, 198, 188, 176, 165, 152, 140,
    128, 115, 103,  90,  79,  67,  57,  47,
     37,  29,  21,  15,  10,   5,   2,   1,
      0,   1,   2,   5,  10,  15,  21,  29,
     37,  47,  57,  67,  79,  90, 103, 115
};

/* Таблиця 2: Пилкоподібний сигнал (64 відліки, лінійне зростання 0..252) */
static const uint8_t wave_saw[TABLE_SIZE] = {
      0,   4,   8,  12,  16,  20,  24,  28,
     32,  36,  40,  44,  48,  52,  56,  60,
     64,  68,  72,  76,  80,  84,  88,  92,
     96, 100, 104, 108, 112, 116, 120, 124,
    128, 132, 136, 140, 144, 148, 152, 156,
    160, 164, 168, 172, 176, 180, 184, 188,
    192, 196, 200, 204, 208, 212, 216, 220,
    224, 228, 232, 236, 240, 244, 248, 252
};

/* Типи станів системи */
typedef enum {
    WAVE_SINE = 0,
    WAVE_SAW  = 1
} WaveType_t;

typedef enum {
    FREQ_100HZ = 0,
    FREQ_500HZ = 1
} FreqMode_t;

/* Змінні для керування DMA */
static uint8_t dma_chan = DMA_INVALID_CHANNEL;
static uint8_t dma_td   = DMA_INVALID_TD;

/* Поточний стан генератора */
static WaveType_t current_wave = WAVE_SINE;
static FreqMode_t current_freq = FREQ_100HZ;
static bool is_running = false;
static uint32_t error_count = 0;

/* Безпечний вивід рядка в UART */
static void UART_Print(const char *str) {
    UART_1_PutString(str);
}

/* Початкова ініціалізація каналу DMA та дескриптора (TD) */
static bool DMA_Setup(void) {
    /* 1 байт за пакет, запит на кожен пакет, старші 16 біт адрес SRAM і периферії */
    dma_chan = DMA_1_DmaInitialize(1u, 1u, HI16(CYDEV_SRAM_BASE), HI16(CYDEV_PERIPH_BASE));
    if (dma_chan == DMA_INVALID_CHANNEL) {
        return false;
    }

    dma_td = CyDmaTdAllocate();
    if (dma_td == DMA_INVALID_TD) {
        return false;
    }

    /* Зациклюємо TD сам на себе (dma_td -> dma_td), інкрементуємо тільки адресу джерела */
    CyDmaTdSetConfiguration(dma_td, TABLE_SIZE, dma_td, CY_DMA_TD_INC_SRC_ADR);
    CyDmaTdSetAddress(dma_td, LO16((uint32_t)wave_sine), LO16((uint32_t)VDAC_1_Data_PTR));
    CyDmaChSetInitialTd(dma_chan, dma_td);

    return true;
}

/* Перемикання форми сигналу з захистом від збоїв DMA */
static void Set_Waveform(WaveType_t wave) {
    const uint8_t *src_ptr = (wave == WAVE_SINE) ? wave_sine : wave_saw;

    /* Зупиняємо канал і скидаємо поточний стан TD перед зміною адреси */
    CyDmaChDisable(dma_chan);
    CyDmaClearPendingDrq(dma_chan);

    CyDmaTdSetAddress(dma_td, LO16((uint32_t)src_ptr), LO16((uint32_t)VDAC_1_Data_PTR));
    CyDmaChSetInitialTd(dma_chan, dma_td);

    current_wave = wave;

    if (is_running) {
        CyDmaChEnable(dma_chan, 1u);
    }
}

/* Перемикання частоти відтворення */
static void Set_Frequency(FreqMode_t freq) {
    uint16_t period = (freq == FREQ_100HZ) ? TIMER_PERIOD_LOW : TIMER_PERIOD_HIGH;

    Timer_1_Stop();
    Timer_1_WritePeriod(period);
    Timer_1_WriteCounter(period); /* Скидаємо лічильник, щоб уникнути довгого першого циклу */

    current_freq = freq;

    if (is_running) {
        Timer_1_Start();
    }
}

/* Увімкнення / вимкнення генерації (додатковий захисний режим) */
static void Set_GeneratorState(bool enable) {
    if (enable) {
        if (!is_running) {
            is_running = true;
            CyDmaClearPendingDrq(dma_chan);
            CyDmaChEnable(dma_chan, 1u);
            Timer_1_Start();
        }
    } else {
        is_running = false;
        Timer_1_Stop();
        CyDmaChDisable(dma_chan);
        /* Безпечний стан: встановлюємо вихід ЦАП у 0 В */
        VDAC_1_SetValue(0u);
    }
}

/* Вивід діагностичної інформації в термінал */
static void Print_Status(void) {
    char buf[128];
    uint8_t dma_state = 0u;
    uint8_t current_td = 0u;

    CyDmaChStatus(dma_chan, &current_td, &dma_state);

    snprintf(buf, sizeof(buf),
             "\r\n--- DIAGNOSTICS ---\r\n"
             "State: %s\r\n"
             "Waveform: %s (64 samples)\r\n"
             "Frequency: %s\r\n"
             "DMA Channel: %u | Active TD: %u | Busy: %s\r\n"
             "Invalid cmds: %lu\r\n"
             "-------------------\r\n",
             is_running ? "RUNNING" : "STOPPED (Safe 0V)",
             (current_wave == WAVE_SINE) ? "SINE" : "SAWTOOTH",
             (current_freq == FREQ_100HZ) ? "100 Hz (T = 10 ms)" : "500 Hz (T = 2 ms)",
             dma_chan, current_td,
             (dma_state & CY_DMA_STATUS_CHAIN_ACTIVE) ? "YES" : "NO",
             error_count);
    UART_Print(buf);
}

static void Print_Help(void) {
    UART_Print("\r\nCommands:\r\n"
               "  [1] Sine wave\r\n"
               "  [2] Sawtooth wave\r\n"
               "  [L] Low frequency (100 Hz)\r\n"
               "  [H] High frequency (500 Hz)\r\n"
               "  [S] Start / Stop (Safe 0V)\r\n"
               "  [?] Diagnostics\r\n");
}

int main(void) {
    CyGlobalIntEnable;

    UART_1_Start();
    VDAC_1_Start();
    VDAC_1_SetValue(0u);

    UART_Print("\r\n=== PSoC 5LP DMA Analog Signal Generator ===\r\n");

    if (!DMA_Setup()) {
        UART_Print("[CRITICAL ERROR] Failed to initialize DMA!\r\n");
        while (1) { } /* Аварійна зупинка у безпечному стані 0 В */
    }

    /* Стартова конфігурація: Синус 100 Гц, генерація активна */
    Set_Waveform(WAVE_SINE);
    Set_Frequency(FREQ_100HZ);
    Set_GeneratorState(true);

    Print_Help();
    Print_Status();

    for (;;) {
        uint8_t rx = UART_1_GetChar();
        if (rx != 0u) {
            /* Ігноруємо символи нового рядка від терміналу */
            if (rx == '\r' || rx == '\n') {
                continue;
            }

            switch (rx) {
                case '1':
                    Set_Waveform(WAVE_SINE);
                    UART_Print("[OK] Waveform: SINE\r\n");
                    break;

                case '2':
                    Set_Waveform(WAVE_SAW);
                    UART_Print("[OK] Waveform: SAWTOOTH\r\n");
                    break;

                case 'l':
                case 'L':
                    Set_Frequency(FREQ_100HZ);
                    UART_Print("[OK] Frequency: 100 Hz\r\n");
                    break;

                case 'h':
                case 'H':
                    Set_Frequency(FREQ_500HZ);
                    UART_Print("[OK] Frequency: 500 Hz\r\n");
                    break;

                case 's':
                case 'S':
                    Set_GeneratorState(!is_running);
                    UART_Print(is_running ? "[OK] Generator STARTED\r\n"
                                          : "[OK] Generator STOPPED (0V)\r\n");
                    break;

                case '?':
                    Print_Status();
                    break;

                default:
                    error_count++;
                    UART_Print("[WARN] Invalid command! Press '?' for status or '1/2/L/H/S'.\r\n");
                    break;
            }
        }
    }
}