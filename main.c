#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c.h"
#include "driver/ledc.h"

#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

// =====================
// LCD I2C + RTC DS1307
// =====================
#define I2C_SDA 21
#define I2C_SCL 22
#define I2C_PORT I2C_NUM_0

#define LCD_ADDR    0x27
#define DS1307_ADDR 0x68

#define LCD_BACKLIGHT 0x08
#define LCD_ENABLE    0x04
#define LCD_RS        0x01

// =====================
// RC522 SPI
// =====================
#define PIN_MISO 19
#define PIN_MOSI 13
#define PIN_SCK  18
#define PIN_CS   5
#define PIN_RST  27

#define SPI_HOST_USED SPI2_HOST

static spi_device_handle_t rc522_spi;

// =====================
// LEDs y buzzer
// =====================
#define LED_VERDE GPIO_NUM_16
#define LED_ROJO  GPIO_NUM_17
#define LED_AZUL  GPIO_NUM_2
#define BUZZER    GPIO_NUM_23

// =====================
// Estado del sistema
// =====================
volatile int sistema_activo = 0;
volatile int actualizar_lcd_ble = 0;

char mensaje_actual[17] = "Sin mensajes";
char hora_actual[9] = "00:00:00";

int64_t ultima_lectura_rfid = 0;
int64_t ultima_actualizacion_hora = 0;

#define RFID_COOLDOWN_MS 4000

// UID autorizado: TARJETA PERMITIDA
uint8_t uid_autorizado[4] = {0x9C, 0x18, 0x8C, 0xBB};

// =====================
// Registros RC522
// =====================
#define CommandReg      0x01
#define ComIrqReg       0x04
#define ErrorReg        0x06
#define FIFODataReg     0x09
#define FIFOLevelReg    0x0A
#define ControlReg      0x0C
#define BitFramingReg   0x0D
#define ModeReg         0x11
#define TxControlReg    0x14
#define TxASKReg        0x15
#define TModeReg        0x2A
#define TPrescalerReg   0x2B
#define TReloadRegH     0x2C
#define TReloadRegL     0x2D
#define VersionReg      0x37

#define PCD_IDLE        0x00
#define PCD_TRANSCEIVE  0x0C
#define PCD_SOFTRESET   0x0F

#define PICC_REQALL     0x52
#define PICC_ANTICOLL   0x93

// =====================
// BLE NUS
// =====================
#define DEVICE_NAME "PanelHMI"

static uint8_t ble_addr_type;

static const ble_uuid128_t nus_service_uuid =
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
                     0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E);

static const ble_uuid128_t nus_rx_uuid =
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
                     0x93, 0xF3, 0xA3, 0xB5, 0x02, 0x00, 0x40, 0x6E);

static const ble_uuid128_t nus_tx_uuid =
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
                     0x93, 0xF3, 0xA3, 0xB5, 0x03, 0x00, 0x40, 0x6E);

static int ble_gap_event(struct ble_gap_event *event, void *arg);

// =====================
// LCD
// =====================
void i2c_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000
    };

    i2c_param_config(I2C_PORT, &conf);
    i2c_driver_install(I2C_PORT, conf.mode, 0, 0, 0);
}

void lcd_write_byte(uint8_t data)
{
    i2c_master_write_to_device(I2C_PORT, LCD_ADDR, &data, 1, pdMS_TO_TICKS(100));
}

void lcd_pulse_enable(uint8_t data)
{
    lcd_write_byte(data | LCD_ENABLE | LCD_BACKLIGHT);
    esp_rom_delay_us(1000);

    lcd_write_byte((data & ~LCD_ENABLE) | LCD_BACKLIGHT);
    esp_rom_delay_us(1000);
}

void lcd_send_nibble(uint8_t nibble, uint8_t mode)
{
    uint8_t data = (nibble & 0xF0) | mode | LCD_BACKLIGHT;
    lcd_pulse_enable(data);
}

void lcd_send_byte(uint8_t value, uint8_t mode)
{
    lcd_send_nibble(value & 0xF0, mode);
    lcd_send_nibble((value << 4) & 0xF0, mode);
}

void lcd_cmd(uint8_t cmd)
{
    lcd_send_byte(cmd, 0);
}

void lcd_data(uint8_t data)
{
    lcd_send_byte(data, LCD_RS);
}

void lcd_init(void)
{
    vTaskDelay(pdMS_TO_TICKS(100));

    lcd_send_nibble(0x30, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    lcd_send_nibble(0x30, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    lcd_send_nibble(0x30, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    lcd_send_nibble(0x20, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    lcd_cmd(0x28);
    vTaskDelay(pdMS_TO_TICKS(5));

    lcd_cmd(0x08);
    vTaskDelay(pdMS_TO_TICKS(5));

    lcd_cmd(0x01);
    vTaskDelay(pdMS_TO_TICKS(5));

    lcd_cmd(0x06);
    vTaskDelay(pdMS_TO_TICKS(5));

    lcd_cmd(0x0C);
    vTaskDelay(pdMS_TO_TICKS(5));
}

void lcd_clear(void)
{
    lcd_cmd(0x01);
    vTaskDelay(pdMS_TO_TICKS(5));
}

void lcd_set_cursor(uint8_t row, uint8_t col)
{
    if (row == 0)
        lcd_cmd(0x80 + col);
    else
        lcd_cmd(0xC0 + col);
}

void lcd_print(const char *str)
{
    while (*str)
    {
        lcd_data(*str++);
    }
}

void lcd_print_16(const char *str)
{
    char buffer[17];

    for (int i = 0; i < 16; i++)
    {
        if (str[i] != '\0')
            buffer[i] = str[i];
        else
            buffer[i] = ' ';
    }

    buffer[16] = '\0';
    lcd_print(buffer);
}

// =====================
// RTC DS1307
// =====================
int bcd_to_dec(uint8_t val)
{
    return ((val >> 4) * 10) + (val & 0x0F);
}

uint8_t dec_to_bcd(int val)
{
    return ((val / 10) << 4) | (val % 10);
}

void poner_hora_default(char *buffer)
{
    buffer[0] = '0';
    buffer[1] = '0';
    buffer[2] = ':';
    buffer[3] = '0';
    buffer[4] = '0';
    buffer[5] = ':';
    buffer[6] = '0';
    buffer[7] = '0';
    buffer[8] = '\0';
}

void ds1307_set_time(int hour, int min, int sec)
{
    uint8_t data[4];

    data[0] = 0x00;
    data[1] = dec_to_bcd(sec);
    data[2] = dec_to_bcd(min);
    data[3] = dec_to_bcd(hour);

    i2c_master_write_to_device(I2C_PORT, DS1307_ADDR, data, 4, pdMS_TO_TICKS(100));
}

void ds1307_get_time(char *buffer)
{
    uint8_t reg = 0x00;
    uint8_t data[3] = {0};

    esp_err_t ret = i2c_master_write_read_device(
        I2C_PORT,
        DS1307_ADDR,
        &reg,
        1,
        data,
        3,
        pdMS_TO_TICKS(100)
    );

    if (ret != ESP_OK)
    {
        poner_hora_default(buffer);
        return;
    }

    int sec  = bcd_to_dec(data[0] & 0x7F);
    int min  = bcd_to_dec(data[1]);
    int hour = bcd_to_dec(data[2] & 0x3F);

    if (hour > 23 || min > 59 || sec > 59)
    {
        poner_hora_default(buffer);
        return;
    }

    buffer[0] = '0' + (hour / 10);
    buffer[1] = '0' + (hour % 10);
    buffer[2] = ':';
    buffer[3] = '0' + (min / 10);
    buffer[4] = '0' + (min % 10);
    buffer[5] = ':';
    buffer[6] = '0' + (sec / 10);
    buffer[7] = '0' + (sec % 10);
    buffer[8] = '\0';
}

// =====================
// Pantallas LCD
// =====================
void lcd_mostrar_bloqueado(void)
{
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("Panel bloqueado");

    lcd_set_cursor(1, 0);
    lcd_print("Acerque cred.");
}

void lcd_mostrar_concedido(void)
{
    ds1307_get_time(hora_actual);

    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("Acceso concedido");

    lcd_set_cursor(1, 0);
    lcd_print(hora_actual);
}

void lcd_mostrar_denegado(void)
{
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("Acceso denegado");

    lcd_set_cursor(1, 0);
    lcd_print("UID no regist.");
}

void lcd_mostrar_estado_activo(void)
{
    ds1307_get_time(hora_actual);

    lcd_clear();

    lcd_set_cursor(0, 0);
    lcd_print_16(mensaje_actual);

    lcd_set_cursor(1, 0);
    lcd_print(hora_actual);
}

// =====================
// Buzzer PWM
// =====================
void buzzer_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = 2000,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ledc_timer_config(&timer);

    ledc_channel_config_t channel = {
        .gpio_num = BUZZER,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };

    ledc_channel_config(&channel);
}

void buzzer_on(void)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 512);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

void buzzer_off(void)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

void buzzer_beep(int tiempo_ms)
{
    buzzer_on();
    vTaskDelay(pdMS_TO_TICKS(tiempo_ms));
    buzzer_off();
}

// =====================
// RC522
// =====================
static void rc522_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {
        (reg << 1) & 0x7E,
        value
    };

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx
    };

    spi_device_transmit(rc522_spi, &t);
}

static uint8_t rc522_read_reg(uint8_t reg)
{
    uint8_t tx[2] = {
        ((reg << 1) & 0x7E) | 0x80,
        0x00
    };

    uint8_t rx[2] = {0};

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx,
        .rx_buffer = rx
    };

    spi_device_transmit(rc522_spi, &t);

    return rx[1];
}

static void rc522_set_bit_mask(uint8_t reg, uint8_t mask)
{
    uint8_t temp = rc522_read_reg(reg);
    rc522_write_reg(reg, temp | mask);
}

static void rc522_clear_bit_mask(uint8_t reg, uint8_t mask)
{
    uint8_t temp = rc522_read_reg(reg);
    rc522_write_reg(reg, temp & (~mask));
}

static void rc522_reset(void)
{
    gpio_set_direction(PIN_RST, GPIO_MODE_OUTPUT);

    gpio_set_level(PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(50));

    gpio_set_level(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    rc522_write_reg(CommandReg, PCD_SOFTRESET);
    vTaskDelay(pdMS_TO_TICKS(50));
}

static void rc522_antenna_on(void)
{
    uint8_t temp = rc522_read_reg(TxControlReg);

    if (!(temp & 0x03))
    {
        rc522_set_bit_mask(TxControlReg, 0x03);
    }
}

static void rc522_init(void)
{
    rc522_reset();

    rc522_write_reg(TModeReg, 0x8D);
    rc522_write_reg(TPrescalerReg, 0x3E);
    rc522_write_reg(TReloadRegL, 30);
    rc522_write_reg(TReloadRegH, 0);

    rc522_write_reg(TxASKReg, 0x40);
    rc522_write_reg(ModeReg, 0x3D);

    rc522_antenna_on();
}

static int rc522_to_card(uint8_t command, uint8_t *sendData, uint8_t sendLen,
                         uint8_t *backData, uint16_t *backLen)
{
    uint8_t waitIRq = 0x00;
    uint8_t n;
    uint16_t i;

    if (command == PCD_TRANSCEIVE)
    {
        waitIRq = 0x30;
    }

    rc522_write_reg(ComIrqReg, 0x7F);
    rc522_set_bit_mask(FIFOLevelReg, 0x80);
    rc522_write_reg(CommandReg, PCD_IDLE);

    for (i = 0; i < sendLen; i++)
    {
        rc522_write_reg(FIFODataReg, sendData[i]);
    }

    rc522_write_reg(CommandReg, command);

    if (command == PCD_TRANSCEIVE)
    {
        rc522_set_bit_mask(BitFramingReg, 0x80);
    }

    i = 5000;

    do
    {
        n = rc522_read_reg(ComIrqReg);
        i--;
    }
    while ((i != 0) && !(n & 0x01) && !(n & waitIRq));

    rc522_clear_bit_mask(BitFramingReg, 0x80);

    if (i == 0)
    {
        return 0;
    }

    if (rc522_read_reg(ErrorReg) & 0x1B)
    {
        return 0;
    }

    if (command == PCD_TRANSCEIVE)
    {
        n = rc522_read_reg(FIFOLevelReg);
        uint8_t lastBits = rc522_read_reg(ControlReg) & 0x07;

        if (lastBits)
            *backLen = (n - 1) * 8 + lastBits;
        else
            *backLen = n * 8;

        if (n > 16)
            n = 16;

        for (i = 0; i < n; i++)
        {
            backData[i] = rc522_read_reg(FIFODataReg);
        }
    }

    return 1;
}

static int rc522_request(uint8_t reqMode, uint8_t *TagType)
{
    uint16_t backBits;
    uint8_t buffer[1];

    buffer[0] = reqMode;

    rc522_write_reg(BitFramingReg, 0x07);

    int status = rc522_to_card(PCD_TRANSCEIVE, buffer, 1, TagType, &backBits);

    if ((status != 1) || (backBits != 0x10))
    {
        return 0;
    }

    return 1;
}

static int rc522_anticoll(uint8_t *serNum)
{
    uint16_t unLen;
    uint8_t buffer[2];

    buffer[0] = PICC_ANTICOLL;
    buffer[1] = 0x20;

    rc522_write_reg(BitFramingReg, 0x00);

    int status = rc522_to_card(PCD_TRANSCEIVE, buffer, 2, serNum, &unLen);

    if (status)
    {
        uint8_t check = 0;

        for (int i = 0; i < 4; i++)
        {
            check ^= serNum[i];
        }

        if (check != serNum[4])
        {
            return 0;
        }

        return 1;
    }

    return 0;
}

// =====================
// Accesos
// =====================
int uid_es_autorizado(uint8_t *uid)
{
    for (int i = 0; i < 4; i++)
    {
        if (uid[i] != uid_autorizado[i])
        {
            return 0;
        }
    }

    return 1;
}

void acceso_concedido(void)
{
    printf("Acceso concedido\n");

    lcd_mostrar_concedido();

    gpio_set_level(LED_ROJO, 0);
    gpio_set_level(LED_AZUL, 0);
    gpio_set_level(LED_VERDE, 1);

    buzzer_beep(500);

    vTaskDelay(pdMS_TO_TICKS(1000));

    gpio_set_level(LED_VERDE, 0);
    gpio_set_level(LED_AZUL, 1);

    sistema_activo = 1;

    strcpy(mensaje_actual, "Sin mensajes");
    actualizar_lcd_ble = 1;
}

void acceso_denegado(void)
{
    printf("Acceso denegado\n");

    lcd_mostrar_denegado();

    gpio_set_level(LED_VERDE, 0);
    gpio_set_level(LED_AZUL, 0);

    buzzer_on();

    for (int i = 0; i < 3; i++)
    {
        gpio_set_level(LED_ROJO, 1);
        vTaskDelay(pdMS_TO_TICKS(300));

        gpio_set_level(LED_ROJO, 0);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    vTaskDelay(pdMS_TO_TICKS(200));
    buzzer_off();

    gpio_set_level(LED_ROJO, 1);

    sistema_activo = 0;

    vTaskDelay(pdMS_TO_TICKS(1000));
    lcd_mostrar_bloqueado();
}

void cerrar_sesion(void)
{
    printf("Cerrando sesion\n");

    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("Cerrando sesion");

    lcd_set_cursor(1, 0);
    lcd_print("Espere...");

    buzzer_beep(500);

    gpio_set_level(LED_AZUL, 0);
    gpio_set_level(LED_VERDE, 0);
    gpio_set_level(LED_ROJO, 1);

    sistema_activo = 0;

    strcpy(mensaje_actual, "Sin mensajes");
    actualizar_lcd_ble = 0;

    vTaskDelay(pdMS_TO_TICKS(500));
    lcd_mostrar_bloqueado();
}

void configurar_salidas(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_ROJO) |
                        (1ULL << LED_VERDE) |
                        (1ULL << LED_AZUL),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&io_conf);

    gpio_set_level(LED_ROJO, 1);
    gpio_set_level(LED_VERDE, 0);
    gpio_set_level(LED_AZUL, 0);
}

// =====================
// BLE
// =====================
static int nus_rx_access_cb(uint16_t conn_handle,
                            uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt,
                            void *arg)
{
    char buffer[64];
    uint16_t om_len = OS_MBUF_PKTLEN(ctxt->om);

    if (om_len >= sizeof(buffer))
        om_len = sizeof(buffer) - 1;

    memset(buffer, 0, sizeof(buffer));
    os_mbuf_copydata(ctxt->om, 0, om_len, buffer);
    buffer[om_len] = '\0';

    if (sistema_activo == 1)
    {
        memset(mensaje_actual, 0, sizeof(mensaje_actual));

        int len = strlen(buffer);
        if (len > 16)
            len = 16;

        strncpy(mensaje_actual, buffer, len);
        mensaje_actual[len] = '\0';

        actualizar_lcd_ble = 1;

        printf("Mensaje BLE recibido: %s\n", mensaje_actual);
    }
    else
    {
        printf("Mensaje BLE ignorado porque el sistema esta bloqueado\n");
    }

    return 0;
}

static int nus_tx_access_cb(uint16_t conn_handle,
                            uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt,
                            void *arg)
{
    return 0;
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &nus_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &nus_rx_uuid.u,
                .access_cb = nus_rx_access_cb,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &nus_tx_uuid.u,
                .access_cb = nus_tx_access_cb,
                .flags = BLE_GATT_CHR_F_NOTIFY,
            },
            {0}
        },
    },
    {0}
};

static void ble_advertise(void)
{
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;

    memset(&fields, 0, sizeof(fields));

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    fields.name = (uint8_t *)DEVICE_NAME;
    fields.name_len = strlen(DEVICE_NAME);
    fields.name_is_complete = 1;

    ble_gap_adv_set_fields(&fields);

    memset(&adv_params, 0, sizeof(adv_params));

    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    ble_gap_adv_start(ble_addr_type, NULL, BLE_HS_FOREVER,
                      &adv_params, ble_gap_event, NULL);
}

static int ble_gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type)
    {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0)
            {
                printf("BLE conectado\n");
            }
            else
            {
                printf("Fallo conexion BLE\n");
                ble_advertise();
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            printf("BLE desconectado\n");
            ble_advertise();
            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            ble_advertise();
            break;

        default:
            break;
    }

    return 0;
}

static void ble_on_sync(void)
{
    ble_hs_id_infer_auto(0, &ble_addr_type);
    ble_advertise();
}

void ble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_init(void)
{
    esp_err_t ret = nvs_flash_init();

    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        nvs_flash_init();
    }

    nimble_port_init();

    ble_svc_gap_device_name_set(DEVICE_NAME);

    ble_svc_gap_init();
    ble_svc_gatt_init();

    ble_gatts_count_cfg(gatt_svcs);
    ble_gatts_add_svcs(gatt_svcs);

    ble_hs_cfg.sync_cb = ble_on_sync;

    nimble_port_freertos_init(ble_host_task);

    printf("BLE iniciado como %s\n", DEVICE_NAME);
}

// =====================
// Main
// =====================
void app_main(void)
{
    printf("Iniciando sistema con LCD + RFID + BLE + RTC...\n");

    configurar_salidas();
    buzzer_init();

    i2c_init();
    lcd_init();

    // AJUSTE DE HORA:
    // Descomenta esta linea UNA SOLA VEZ, cambia la hora real,
    // sube el codigo, verifica que corra y luego vuelve a comentarla.
     ds1307_set_time(10, 0, 0);

    sistema_activo = 0;
    lcd_mostrar_bloqueado();

    ble_init();

    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_MISO,
        .mosi_io_num = PIN_MOSI,
        .sclk_io_num = PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1
    };

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 500000,
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 7
    };

    spi_bus_initialize(SPI_HOST_USED, &buscfg, SPI_DMA_CH_AUTO);
    spi_bus_add_device(SPI_HOST_USED, &devcfg, &rc522_spi);

    rc522_init();

    uint8_t version = rc522_read_reg(VersionReg);

    printf("Version RC522: 0x%02X\n", version);

    if (version == 0x00 || version == 0xFF)
    {
        printf("No se detecta el RC522. Revisa conexiones SPI.\n");

        lcd_clear();
        lcd_set_cursor(0, 0);
        lcd_print("Error RC522");

        lcd_set_cursor(1, 0);
        lcd_print("Revise cables");
    }
    else
    {
        printf("RC522 detectado correctamente.\n");
        printf("Acerque una tarjeta...\n");
    }

    while (1)
    {
        int64_t ahora_ms = esp_timer_get_time() / 1000;

        if (sistema_activo == 1)
        {
            gpio_set_level(LED_AZUL, 1);

            if (actualizar_lcd_ble == 1)
            {
                actualizar_lcd_ble = 0;
                lcd_mostrar_estado_activo();
                ultima_actualizacion_hora = ahora_ms;
            }

            if ((ahora_ms - ultima_actualizacion_hora) >= 1000)
            {
                ultima_actualizacion_hora = ahora_ms;
                lcd_mostrar_estado_activo();
            }
        }

        uint8_t tagType[2];
        uint8_t uid[5];

        if ((ahora_ms - ultima_lectura_rfid) > RFID_COOLDOWN_MS)
        {
            if (rc522_request(PICC_REQALL, tagType))
            {
                if (rc522_anticoll(uid))
                {
                    ultima_lectura_rfid = ahora_ms;

                    printf("Tarjeta detectada. UID: ");

                    for (int i = 0; i < 4; i++)
                    {
                        printf("%02X ", uid[i]);
                    }

                    printf("\n");

                    lcd_clear();
                    lcd_set_cursor(0, 0);
                    lcd_print("UID detectado");

                    lcd_set_cursor(1, 0);

                    char uid_text[17];
                    const char hex[] = "0123456789ABCDEF";

                    uid_text[0]  = hex[(uid[0] >> 4) & 0x0F];
                    uid_text[1]  = hex[uid[0] & 0x0F];
                    uid_text[2]  = ' ';
                    uid_text[3]  = hex[(uid[1] >> 4) & 0x0F];
                    uid_text[4]  = hex[uid[1] & 0x0F];
                    uid_text[5]  = ' ';
                    uid_text[6]  = hex[(uid[2] >> 4) & 0x0F];
                    uid_text[7]  = hex[uid[2] & 0x0F];
                    uid_text[8]  = ' ';
                    uid_text[9]  = hex[(uid[3] >> 4) & 0x0F];
                    uid_text[10] = hex[uid[3] & 0x0F];
                    uid_text[11] = '\0';

                    lcd_print(uid_text);

                    vTaskDelay(pdMS_TO_TICKS(700));

                    if (uid_es_autorizado(uid))
                    {
                        if (sistema_activo == 0)
                        {
                            acceso_concedido();
                        }
                        else
                        {
                            cerrar_sesion();
                        }
                    }
                    else
                    {
                        if (sistema_activo == 0)
                        {
                            acceso_denegado();
                        }
                        else
                        {
                            printf("UID no autorizado ignorado en estado activo\n");
                            lcd_mostrar_estado_activo();
                            gpio_set_level(LED_AZUL, 1);
                        }
                    }

                    vTaskDelay(pdMS_TO_TICKS(1500));
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}