#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define SUMD_UART_NUM       UART_NUM_1
#define TXD_PIN             GPIO_NUM_17
#define RXD_PIN             GPIO_NUM_16
#define RX_BUF_SIZE         256

#define SUMD_HEADER_VENDOR  0xA8

#define TARGET_CHANNEL      10      

#define RELAY1_PIN          GPIO_NUM_22
#define RELAY2_PIN          GPIO_NUM_23
#define RELAY3_PIN          GPIO_NUM_27

#define TRIGGER_THRESHOLD   12000

static const char *TAG = "SUMD_1CH";

uint8_t  state = 0;        
uint8_t  channel_count = 0;
uint8_t  ch_index = 0;

uint16_t ch_value = 0;
uint16_t target_value = 0;

uint8_t *data;


void sumd_task(void *arg)
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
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

    while (1) {
        int len = uart_read_bytes(SUMD_UART_NUM, data, RX_BUF_SIZE,
                                  20 / portTICK_PERIOD_MS);

        for (int i = 0; i < len; i++) {
            uint8_t byte = data[i];

            switch (state) {

                case 0:
                    if (byte == SUMD_HEADER_VENDOR) {
                        state = 1;
                    }
                    break;


                case 1:
                    if (byte == 0x01 || byte == 0x81) {   
                        state = 2;
                    } else {
                        state = 0;   
                    }
                    break;

                case 2:
                    channel_count = byte;
                    if (channel_count == 0 || channel_count > 32) {
                        state = 0;   
                    } else {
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

                    if (ch_index == TARGET_CHANNEL) {
                        target_value = ch_value;
                        // ESP_LOGI(TAG, "CH%d = %d", TARGET_CHANNEL, target_value);
                    }

                    ch_index++;

                    if (ch_index >= channel_count) {
            
                        state = 0;
                    } else {
                        state = 3;
                    }
                    break;
            }
        }
    }
}

void control_task(void *arg)
{
    gpio_set_direction(RELAY1_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(RELAY2_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(RELAY3_PIN, GPIO_MODE_OUTPUT);

    gpio_set_level(RELAY1_PIN, 1);
    gpio_set_level(RELAY2_PIN, 1);
    gpio_set_level(RELAY3_PIN, 1);

    uint8_t relay_index = 0;  
    uint8_t last_state = 0;  

    while (1) {

        uint16_t value = target_value;

        uint8_t current_state = (value >= TRIGGER_THRESHOLD) ? 1 : 0;

        if (current_state == 1 && last_state == 0) {

            relay_index++;
            if (relay_index >= 4) relay_index = 0;

            gpio_set_level(RELAY1_PIN, 1);
            gpio_set_level(RELAY2_PIN, 1);
            gpio_set_level(RELAY3_PIN, 1);

            if (relay_index == 1) gpio_set_level(RELAY1_PIN, 0);
            if (relay_index == 2) gpio_set_level(RELAY2_PIN, 0);
            if (relay_index == 3) gpio_set_level(RELAY3_PIN, 0);

            ESP_LOGI(TAG, "Relay aktif: %d", relay_index );
        }

        last_state = current_state;

        vTaskDelay(pdMS_TO_TICKS(50));  
    }
}

void app_main(void)
{
    xTaskCreate(sumd_task, "sumd_task", 2048, NULL, 10, NULL);
     xTaskCreate(control_task, "control_task", 2048, NULL, 5, NULL);
}
