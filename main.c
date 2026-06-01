#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/timer.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "driver/uart.h"

#define MCP4123_SPI_HOST      HSPI_HOST
#define MCP4123_SPI_MODE      0         // SPI mode 0
#define MCP4123_CS_IO         GPIO_NUM_5
#define MCP4123_MOSI_IO       GPIO_NUM_23
#define MCP4123_MISO_IO       GPIO_NUM_19
#define MCP4123_SCLK_IO       GPIO_NUM_18
#define MCP4132_WIPER_REGISTER 0x00

#define UART_PORT_NUM UART_NUM_0
#define UART_TX_IO GPIO_NUM_1
#define UART_RX_IO GPIO_NUM_3
#define UART_BUF_SIZE 1024

static spi_device_handle_t mcp4123_handle = NULL;
static adc_oneshot_unit_handle_t adc1_handle;

//_________________________________________________________
//funciones
//_________________________________________________________

void spi_bus_init(void) {
    spi_bus_config_t buscfg = {
        .mosi_io_num = MCP4123_MOSI_IO,
        .miso_io_num = MCP4123_MISO_IO,
        .sclk_io_num = MCP4123_SCLK_IO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16,
    };

    esp_err_t ret = spi_bus_initialize(MCP4123_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        printf("Error inicializando el bus SPI: %d\n", ret);
        return;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 1000000, // 1 MHz
        .mode = MCP4123_SPI_MODE,
        .spics_io_num = MCP4123_CS_IO,
        .queue_size = 1,
        .cs_ena_pretrans = 0,
        .cs_ena_posttrans = 0,
    };

    ret = spi_bus_add_device(MCP4123_SPI_HOST, &devcfg, &mcp4123_handle);
    if (ret != ESP_OK) {
        printf("Error agregando dispositivo SPI MCP4123: %d\n", ret);
    }
}

void uart_init(void) {
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    uart_param_config(UART_PORT_NUM, &uart_config);
    uart_set_pin(UART_PORT_NUM, UART_TX_IO, UART_RX_IO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(UART_PORT_NUM, UART_BUF_SIZE * 2, 0, 0, NULL, 0);
}

void mcp4123_write_register(uint8_t address, uint8_t value) {
    if (mcp4123_handle == NULL) {
        printf("SPI device no inicializado\n");
        return;
    }

    uint8_t tx_data[2] = { address, value };

    spi_transaction_t transaction = {
        .length = 16,
        .tx_buffer = tx_data,
        .flags = 0,
    };

    esp_err_t ret = spi_device_transmit(mcp4123_handle, &transaction);
    if (ret != ESP_OK) {
        printf("Error escribiendo registro MCP4123: %d\n", ret);
    }
}

uint8_t mcp4132_read_register(uint8_t address) {
    if (mcp4123_handle == NULL) {
        printf("SPI device no inicializado\n");
        return 0;
    }

    uint8_t tx_data[2] = { address, 0x00 };
    uint8_t rx_data[2] = { 0 };

    spi_transaction_t transaction = {
        .length = 16,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
        .flags = 0,
    };

    esp_err_t ret = spi_device_transmit(mcp4123_handle, &transaction);
    if (ret != ESP_OK) {
        printf("Error leyendo registro MCP4132: %d\n", ret);
        return 0;
    }

    return rx_data[1] & 0x7F;
}


//2. se define un periodo de muestreo
#define SAMPLE_PERIOD_US 1000 

void app_main() {
    //4.configuramos el reloj que nos ayuda a leer el adc
    timer_config_t timer_cfg = {
        .divider = 80, // vamos a trabajar con 1 MHz
        .counter_dir = TIMER_COUNT_UP,
        .counter_en = TIMER_PAUSE,
        .alarm_en = TIMER_ALARM_DIS,
        .auto_reload = false,
    };

    //5. inicializamos el timer
    timer_init(TIMER_GROUP_0, TIMER_0, &timer_cfg);
    //6. le asignamos valor de 0 al timer
    timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);

    // Inicializamos el bus SPI para el MCP4123/MCP4132
    spi_bus_init();
    // Inicializamos UART para enviar el valor del wiper
    uart_init();

    //7. se hace la configuracion de inicializacion, es un formulario para decir que ADC usare
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1, // aca estoy diciendo que quiero usar el ADC1
    };
    //8.Enviamos el formulario para que se configure el adc que vamos a usar
    adc_oneshot_new_unit(&init_config, &adc1_handle);

    //9. se configura el canal como formulario
    adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12, // atenuacion de 12dB, es decir leer de 0 a 3.3V
    };

    //10. se envia el formulario de la configuracion de canal
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_6, &chan_config);

    int raw = 0;
    uint64_t timer_value = 0;
    uint8_t current_wiper = 0;
    char uart_msg[64];

    timer_start(TIMER_GROUP_0, TIMER_0);

    while (1) {
        timer_get_counter_value(TIMER_GROUP_0, TIMER_0, &timer_value);

        if (timer_value >= SAMPLE_PERIOD_US) {
            adc_oneshot_read(adc1_handle, ADC_CHANNEL_6, &raw);
            timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);

            float voltage = (raw * 3.3f) / 4095.0f;
            uint8_t next_wiper = current_wiper;

            if (voltage > 1.4f) {
                next_wiper = 95;
            } else if (voltage < 0.9f) {
                next_wiper = 42;
            }

            if (next_wiper != current_wiper) {
                mcp4123_write_register(MCP4132_WIPER_REGISTER, next_wiper);
                current_wiper = next_wiper;
            }

            int len = snprintf(uart_msg, sizeof(uart_msg), "wiper N=%u V=%.3f\r\n", current_wiper, voltage);
            if (len > 0) {
                uart_write_bytes(UART_PORT_NUM, uart_msg, len);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
