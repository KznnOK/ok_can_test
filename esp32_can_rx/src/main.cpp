#include <Arduino.h>
#include "driver/twai.h"

// ESP32-WROOM: CAN TX = GPIO 5, CAN RX = GPIO 4
static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_5;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_4;

void setup()
{
    Serial.begin(115200);
    delay(200);

    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK &&
        twai_start() == ESP_OK)
    {
        Serial.println("CAN Started (ESP32-WROOM TX=5 RX=4 1Mbps)");
    }
    else
    {
        Serial.println("CAN Init Failed");
    }
}

void loop()
{
    static uint32_t last_diag_ms = 0;
    static uint32_t rx_total = 0;

    twai_message_t msg;
    if (twai_receive(&msg, pdMS_TO_TICKS(100)) == ESP_OK)
    {
        rx_total++;
        if (msg.identifier == 0x100 && msg.data_length_code == 8)
        {
            int16_t fl = (int16_t)(msg.data[0] | (msg.data[1] << 8));
            int16_t fr = (int16_t)(msg.data[2] | (msg.data[3] << 8));
            int16_t rl = (int16_t)(msg.data[4] | (msg.data[5] << 8));
            int16_t rr = (int16_t)(msg.data[6] | (msg.data[7] << 8));

            Serial.printf(
                "ID=0x%03X DLC=%d FL=%d FR=%d RL=%d RR=%d\n",
                msg.identifier,
                msg.data_length_code,
                fl, fr, rl, rr);
        }
        else
        {
            Serial.printf("ID=0x%03X DLC=%d\n", msg.identifier, msg.data_length_code);
        }
    }
    else if (millis() - last_diag_ms >= 1000)
    {
        last_diag_ms = millis();
        twai_status_info_t st;
        if (twai_get_status_info(&st) == ESP_OK)
        {
            Serial.printf(
                "[DIAG] no_rx total=%lu state=%d rx_err=%lu bus_err=%lu\n",
                (unsigned long)rx_total,
                (int)st.state,
                (unsigned long)st.rx_error_counter,
                (unsigned long)st.bus_error_count);
        }
    }
}
