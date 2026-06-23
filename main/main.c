#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "driver/ledc.h"
#include "led_strip.h"
#include "esp_err.h"

#define SUMD_UART_NUM UART_NUM_1
#define TXD_PIN GPIO_NUM_8
#define RXD_PIN GPIO_NUM_7
#define RX_BUF_SIZE 256

#define SUMD_HEADER_VENDOR 0xA8

#define TARGET_CHANNEL 8
#define SECOND_CHANNEL 6

#define RELAY1_PIN GPIO_NUM_10
#define RELAY2_PIN GPIO_NUM_2
#define RELAY3_PIN GPIO_NUM_3

#define SERVO_GPIO 9
#define SERVO_FREQ 50
#define SERVO_POSA 650
#define SERVO_POSB 450
#define SERVO_POSC 850

#define LEDC_TIMER LEDC_TIMER_0
#define LEDC_MODE LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL LEDC_CHANNEL_0
#define LEDC_RES LEDC_TIMER_14_BIT

#define LED_GPIO 21
#define LED_COUNT 9

static const char *TAG = "SUMD_1CH";

uint8_t state = 0;
uint8_t channel_count = 0;
uint8_t ch_index = 0;

uint16_t ch_value = 0;
uint16_t target_value_A = 0;
uint16_t target_value_B = 0;

uint8_t *data;

int8_t seq = 0;

static led_strip_handle_t strip;

void NeoConf(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_GPIO,
        .max_leds = LED_COUNT,
    };

    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .flags.with_dma = false,
    };

    ESP_ERROR_CHECK(
        led_strip_new_rmt_device(&strip_config, &rmt_config, &strip));
}

static uint32_t servo_us_to_duty(uint32_t us)
{
    uint32_t duty_max = (1 << LEDC_RES) - 1;
    return (us * duty_max) / 20000;
}

static void servo_set_us(uint32_t us)
{
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, servo_us_to_duty(us));
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
}

static void servo_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .duty_resolution = LEDC_RES,
        .freq_hz = SERVO_FREQ,
        .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&timer);

    ledc_channel_config_t channel = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_MODE,
        .channel = LEDC_CHANNEL,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0};
    ledc_channel_config(&channel);
}

void sumd_task(void *arg)
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_driver_install(SUMD_UART_NUM, RX_BUF_SIZE, 0, 0, NULL, 0);
    uart_param_config(SUMD_UART_NUM, &uart_config);
    uart_set_pin(SUMD_UART_NUM, TXD_PIN, RXD_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    data = malloc(RX_BUF_SIZE);

    ESP_LOGI(TAG, "SUMD 1-Channel Reader Started");

    while (1)
    {
        int len = uart_read_bytes(SUMD_UART_NUM, data, RX_BUF_SIZE,
                                  20 / portTICK_PERIOD_MS);

        for (int i = 0; i < len; i++)
        {
            uint8_t byte = data[i];

            switch (state)
            {

            case 0:
                if (byte == SUMD_HEADER_VENDOR)
                {
                    state = 1;
                }
                break;

            case 1:
                if (byte == 0x01 || byte == 0x81)
                {
                    state = 2;
                }
                else
                {
                    state = 0;
                }
                break;

            case 2:
                channel_count = byte;
                if (channel_count == 0 || channel_count > 32)
                {
                    state = 0;
                }
                else
                {
                    ch_index = 0;
                    state = 3;
                }
                break;

            case 3:
                ch_value = byte << 8;
                state = 4;
                break;

            case 4:
                ch_value |= byte;

                if (ch_index == TARGET_CHANNEL)
                {
                    target_value_A = ch_value;
                    // ESP_LOGI(TAG, "CH%d = %d", TARGET_CHANNEL, target_value_A);
                }
                else if (ch_index == SECOND_CHANNEL)
                {
                    target_value_B = ch_value;
                    // ESP_LOGI(TAG, "CH%d = %d", SECOND_CHANNEL, target_value_B);
                }

                ch_index++;

                if (ch_index >= channel_count)
                {

                    state = 0;
                }
                else
                {
                    state = 3;
                }
                break;
            }
        }
    }
}

void control_task(void *arg)
{

    bool stateR1 = 0, stateR2 = 0, stateR3 = 0;
    bool stopA = 0, stopB = 0, stopC = 0;
    bool stopA_pending = 0;
    bool stopB_pending = 0;
    bool stopC_pending = 0;

    uint32_t stopA_timer = 0;
    uint32_t stopB_timer = 0;
    uint32_t stopC_timer = 0;

    gpio_set_direction(RELAY1_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(RELAY2_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(RELAY3_PIN, GPIO_MODE_OUTPUT);

    // Relay OFF (active LOW)
    gpio_set_level(RELAY1_PIN, 0);
    gpio_set_level(RELAY2_PIN, 0);
    gpio_set_level(RELAY3_PIN, 0);

    while (1)
    {
        /////////////////SERVO///////////////

        if (target_value_B < 9000)
            servo_set_us(SERVO_POSA);
        else if (target_value_B > 11000 && target_value_B < 13000)
            servo_set_us(SERVO_POSB);
        else if (target_value_B > 15000)
            servo_set_us(SERVO_POSC);

        ///////////////RELAY////////////////

        if (target_value_A > 9500 && target_value_A < 11000 && stateR1 == 0)
        {
            gpio_set_level(RELAY1_PIN, 1);
            stateR1 = 1;
            stopA = 1;
            seq = 1;
            ESP_LOGI(TAG, "RELAY1 ON");
        }

        else if (target_value_A > 11000 && target_value_A < 13000 && stateR2 == 0)
        {
            gpio_set_level(RELAY2_PIN, 1);
            stateR2 = 1;
            stopB = 1;
            seq = 2;
            ESP_LOGI(TAG, "RELAY2 ON");
        }

        else if (target_value_A > 14000 && target_value_A < 17000 && stateR3 == 0)
        {
            gpio_set_level(RELAY3_PIN, 1);
            stateR3 = 1;
            stopC = 1;
            seq = 3;
            ESP_LOGI(TAG, "RELAY3 ON");
        }

        else if (target_value_A < 9000)
        {
            stateR1 = 0;
            stateR2 = 0;
            stateR3 = 0;
            gpio_set_level(RELAY1_PIN, 0);
            gpio_set_level(RELAY2_PIN, 0);
            gpio_set_level(RELAY3_PIN, 0);
            seq = 0;
        }

        uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;

        // ================= RELAY A =================
        if (stopA && !stopA_pending)
        {
            stopA_timer = now;
            stopA_pending = 1;
        }

        if (stopA_pending && (now - stopA_timer >= 10000))
        {
            gpio_set_level(RELAY1_PIN, 0);
            stopA = 0;
            stopA_pending = 0;
            ESP_LOGI(TAG, "RELAY1 OFF");
        }

        // ================= RELAY B =================
        if (stopB && !stopB_pending)
        {
            stopB_timer = now;
            stopB_pending = 1;
        }

        if (stopB_pending && (now - stopB_timer >= 10000))
        {
            gpio_set_level(RELAY2_PIN, 0);
            stopB = 0;
            stopB_pending = 0;
            ESP_LOGI(TAG, "RELAY2 OFF");
        }

        // ================= RELAY C =================
        if (stopC && !stopC_pending)
        {
            stopC_timer = now;
            stopC_pending = 1;
        }

        if (stopC_pending && (now - stopC_timer >= 10000))
        {
            gpio_set_level(RELAY3_PIN, 0);
            stopC = 0;
            stopC_pending = 0;
            ESP_LOGI(TAG, "RELAY3 OFF");
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void led_task()
{
    // STEP 1 - Power on glow biru
    for (int b = 0; b < 60; b += 3)
    {
        for (int i = 0; i < 9; i++)
        {
            led_strip_set_pixel(strip, i, 0, 0, b);
        }
        led_strip_refresh(strip);
        vTaskDelay(pdMS_TO_TICKS(40));
    }

    // STEP 2 - Scanner kiri ke kanan
    for (int i = 0; i < 9; i++)
    {
        led_strip_clear(strip);
        led_strip_set_pixel(strip, i, 0, 0, 80);
        led_strip_refresh(strip);
        vTaskDelay(pdMS_TO_TICKS(70));
    }

    // STEP 3 - Scanner balik
    for (int i = 8; i >= 0; i--)
    {
        led_strip_clear(strip);
        led_strip_set_pixel(strip, i, 0, 0, 80);
        led_strip_refresh(strip);
        vTaskDelay(pdMS_TO_TICKS(70));
    }

    // STEP 4 - Loading bar per 3 LED
    for (int g = 0; g < 3; g++)
    {

        for (int i = 0; i < 3; i++)
        {
            led_strip_set_pixel(strip, g * 3 + i, 0, 80, 0);
        }

        led_strip_refresh(strip);
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    // STEP 5 - Pulse energi (ungu)
    for (int r = 0; r < 2; r++)
    {

        for (int b = 10; b < 80; b += 5)
        {
            for (int i = 0; i < 9; i++)
            {
                led_strip_set_pixel(strip, i, b, 0, b);
            }
            led_strip_refresh(strip);
            vTaskDelay(pdMS_TO_TICKS(25));
        }

        for (int b = 80; b > 10; b -= 5)
        {
            for (int i = 0; i < 9; i++)
            {
                led_strip_set_pixel(strip, i, b, 0, b);
            }
            led_strip_refresh(strip);
            vTaskDelay(pdMS_TO_TICKS(25));
        }
    }

    // STEP 6 - Rotating RGB
    for (int r = 0; r < 9; r++)
    {

        led_strip_clear(strip);

        led_strip_set_pixel(strip, (r) % 9, 80, 0, 0);
        led_strip_set_pixel(strip, (r + 3) % 9, 0, 80, 0);
        led_strip_set_pixel(strip, (r + 6) % 9, 0, 0, 80);

        led_strip_refresh(strip);
        vTaskDelay(pdMS_TO_TICKS(120));
    }

    // STEP 7 - Knight rider cepat
    for (int k = 0; k < 3; k++)
    {

        for (int i = 0; i < 9; i++)
        {
            led_strip_clear(strip);
            led_strip_set_pixel(strip, i, 80, 0, 0);
            led_strip_refresh(strip);
            vTaskDelay(pdMS_TO_TICKS(40));
        }

        for (int i = 8; i >= 0; i--)
        {
            led_strip_clear(strip);
            led_strip_set_pixel(strip, i, 80, 0, 0);
            led_strip_refresh(strip);
            vTaskDelay(pdMS_TO_TICKS(40));
        }
    }

    // STEP 8 - Flash putih system ready
    for (int i = 0; i < 9; i++)
    {
        led_strip_set_pixel(strip, i, 80, 80, 80);
    }
    led_strip_refresh(strip);
    vTaskDelay(pdMS_TO_TICKS(300));

    // STEP 9 - Fade out
    for (int b = 80; b > 0; b -= 4)
    {

        for (int i = 0; i < 9; i++)
        {
            led_strip_set_pixel(strip, i, b, b, b);
        }

        led_strip_refresh(strip);
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    led_strip_clear(strip);

    while (1)
    {
        if (seq == 0)
        {
            if (target_value_B < 9000)
            {
                for (int i = 3; i < 6; i++)
                {
                    led_strip_set_pixel(strip, i, 0, 0, 150);
                    led_strip_refresh(strip);
                }
            }
            else
            {
                for (int i = 3; i < 6; i++)
                {
                    led_strip_set_pixel(strip, i, 0, 0, 150);
                    led_strip_refresh(strip);
                }
                vTaskDelay(pdMS_TO_TICKS(750));
                led_strip_clear(strip);
                vTaskDelay(pdMS_TO_TICKS(750));
            }

            for (int i = 0; i < 3; i++)
            {
                led_strip_set_pixel(strip, i, 0, 0, 0);
                led_strip_refresh(strip);
            }
            for (int i = 6; i < 9; i++)
            {
                led_strip_set_pixel(strip, i, 0, 0, 0);
                led_strip_refresh(strip);
            }
        }

        else if (seq == 1)
        {
            if (target_value_B < 9000)
            {
                for (int i = 0; i < 3; i++)
                {
                    led_strip_set_pixel(strip, i, 0, 0, 150);
                    led_strip_refresh(strip);
                }
            }
            else
            {
                for (int i = 0; i < 3; i++)
                {
                    led_strip_set_pixel(strip, i, 0, 0, 150);
                    led_strip_refresh(strip);
                }
                vTaskDelay(pdMS_TO_TICKS(750));
                led_strip_clear(strip);
                vTaskDelay(pdMS_TO_TICKS(750));
            }

            for (int i = 3; i < 9; i++)
            {
                led_strip_set_pixel(strip, i, 0, 0, 0);
                led_strip_refresh(strip);
            }
        }

        else if (seq == 2)
        {
            if (target_value_B < 9000)
            {
                for (int i = 6; i < 9; i++)
                {
                    led_strip_set_pixel(strip, i, 0, 0, 150);
                    led_strip_refresh(strip);
                }
            }
            else
            {
                for (int i = 6; i < 9; i++)
                {
                    led_strip_set_pixel(strip, i, 0, 0, 150);
                    led_strip_refresh(strip);
                }
                vTaskDelay(pdMS_TO_TICKS(750));
                led_strip_clear(strip);
                vTaskDelay(pdMS_TO_TICKS(750));
            }

            for (int i = 0; i < 6; i++)
            {
                led_strip_set_pixel(strip, i, 0, 0, 0);
                led_strip_refresh(strip);
            }
        }

        else
        {
            for (int i = 0; i < 9; i++)
            {
                led_strip_set_pixel(strip, i, 0, 0, 0);
                led_strip_refresh(strip);
            }
        }
        // ESP_LOGI(TAG,"SEQ: %d",seq);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void)
{
    servo_init();
    NeoConf();
    xTaskCreate(sumd_task, "sumd_task", 2048, NULL, 10, NULL);
    xTaskCreate(control_task, "control_task", 2048, NULL, 5, NULL);
    xTaskCreate(led_task, "indicator", 2048, NULL, 4, NULL);
}
