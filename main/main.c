#include <stdio.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <ctype.h>
#include <math.h>

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "lwip/netdb.h"

#include "as5600_lib.h"
#include "init.h"
#include "bldc_pwm.h"
#include "bno055.h"
#include "driver/gpio.h"

static const char *TAG = "MAIN";

#define M1_PWM_GPIO   16
#define M1_REV_GPIO   17

#define M2_PWM_GPIO   18
#define M2_REV_GPIO   8

#define M3_PWM_GPIO   20
#define M3_REV_GPIO   21

#define MOTOR_PWM_FREQ_HZ      50        // ESC tipico
#define MOTOR_PWM_RES_HZ       1000000   // resolucion de 1 MHz -> 1 tick = 1 us
#define MOTOR_PWM_BOTTOM_DUTY  55        // ~= 1100us -> minimo del ESC 
#define MOTOR_PWM_TOP_DUTY     97        // ~= 1940us -> maximo del ESC 

#define WIFI_SSID         CONFIG_APP_WIFI_SSID
#define WIFI_PASS         CONFIG_APP_WIFI_PASSWORD
#define SERVER_IP_STRING  CONFIG_APP_SERVER_IP
#define SERVER_PORT       CONFIG_APP_SERVER_PORT

#define DEFAULT_PERCENT        ((float)CONFIG_APP_MOTOR_DEFAULT_PERCENT)
#define CMD_RX_BUFFER_LEN      128
#define CMD_LINE_BUFFER_LEN    256
#define SERVER_RECONNECT_DELAY_MS 2000

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1
#define WIFI_MAXIMUM_RETRY 5

static bldc_pwm_motor_t motor1;
static bldc_pwm_motor_t motor2;
static bldc_pwm_motor_t motor3;

static EventGroupHandle_t s_wifi_event_group;
static int s_retry_num = 0;
static float s_default_percent = DEFAULT_PERCENT;

static void motor_apply_duty(bldc_pwm_motor_t *motor, float duty, const char *name)
{
    esp_err_t err = bldc_set_duty_motor(motor, duty);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "No se pudo aplicar duty %.1f%% a %s (err=0x%x)", duty, name, err);
    }
}

static void motor_apply_duty_triplet(float duty_m1, float duty_m2, float duty_m3);
static void process_command_line(char *line);
static void command_client_task(void *pvParameters);
static void wifi_init_sta(void);

static float clamp_percent(float value)
{
    if (value > 100.0f) {
        return 100.0f;
    }
    if (value < -100.0f) {
        return -100.0f;
    }
    return value;
}

static void motor_stop(void)
{
    motor_apply_duty_triplet(0.0f, 0.0f, 0.0f);
}

static void motor_drive_pattern(float base_percent, float scale_m1, float scale_m2, float scale_m3, const char *label)
{
    float duty_m1 = clamp_percent(base_percent * scale_m1);
    float duty_m2 = clamp_percent(base_percent * scale_m2);
    float duty_m3 = clamp_percent(base_percent * scale_m3);
    ESP_LOGI(TAG, "Orden motores %s -> duty [%.1f, %.1f, %.1f]", label, duty_m1, duty_m2, duty_m3);
    motor_apply_duty_triplet(duty_m1, duty_m2, duty_m3);
}

static void motor_apply_duty_triplet(float duty_m1, float duty_m2, float duty_m3)
{
    motor_apply_duty(&motor1, clamp_percent(duty_m1), "motor1");
    motor_apply_duty(&motor2, clamp_percent(duty_m2), "motor2");
    motor_apply_duty(&motor3, clamp_percent(duty_m3), "motor3");
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < WIFI_MAXIMUM_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGW(TAG, "Intentando reconectar al AP (intento %d)", s_retry_num);
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
        ESP_LOGW(TAG, "Conexion Wi-Fi perdida");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "IP obtenida: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
#ifdef CONFIG_ESP_WIFI_SAE_SUPPORT
            .sae_pwe_h2e = WPA3_SAE_PWE_BOTH,
#endif
            .pmf_cfg = {
                .capable = true,
                .required = false,
            },
        },
    };

    if (strlen((const char *)wifi_config.sta.password) == 0) {
        wifi_config.sta.threshold.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "wifi_init_sta finalizado. Esperando conexion...");

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE, portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "Conectado al AP: %s", WIFI_SSID);
    } else if (bits & WIFI_FAIL_BIT) {
        ESP_LOGE(TAG, "No se pudo conectar al AP: %s", WIFI_SSID);
    } else {
        ESP_LOGE(TAG, "Evento Wi-Fi inesperado");
    }
}

static void process_command_line(char *line)
{
    if (line == NULL || *line == '\0') {
        return;
    }

    char *cmd = strtok(line, " ");
    if (cmd == NULL) {
        return;
    }

    for (char *p = cmd; *p; ++p) {
        *p = (char)toupper((unsigned char)*p);
    }

    if (strcmp(cmd, "STOP") == 0 || strcmp(cmd, "ALTO") == 0) {
        ESP_LOGI(TAG, "Comando STOP recibido");
        motor_stop();
        return;
    }

    if (strcmp(cmd, "SPEED") == 0 || strcmp(cmd, "POTENCIA") == 0) {
        char *arg = strtok(NULL, " ");
        if (arg != NULL) {
            float percent = clamp_percent(strtof(arg, NULL));
            s_default_percent = percent;
            ESP_LOGI(TAG, "Potencia base actualizada a %.1f%%", s_default_percent);
        } else {
            ESP_LOGW(TAG, "SPEED requiere un valor (0-100)");
        }
        return;
    }

    float percent = s_default_percent;
    char *arg = strtok(NULL, " ");
    if (arg != NULL) {
        percent = clamp_percent(strtof(arg, NULL));
    }

    if (strcmp(cmd, "FORWARD") == 0 || strcmp(cmd, "ADELANTE") == 0 || strcmp(cmd, "FWD") == 0) {
        motor_drive_pattern(percent, 1.0f, 0.0f, -1.0f, "Avance");
        return;
    }

    if (strcmp(cmd, "BACKWARD") == 0 || strcmp(cmd, "ATRAS") == 0 || strcmp(cmd, "REV") == 0) {
        motor_drive_pattern(percent, -1.0f, 0.0f, 1.0f, "Retroceso");
        return;
    }

    if (strcmp(cmd, "LEFT") == 0 || strcmp(cmd, "IZQUIERDA") == 0) {
        motor_drive_pattern(percent, -1.0f, 1.0f, -1.0f, "Giro izquierda");
        return;
    }

    if (strcmp(cmd, "RIGHT") == 0 || strcmp(cmd, "DERECHA") == 0) {
        motor_drive_pattern(percent, 1.0f, -1.0f, 1.0f, "Giro derecha");
        return;
    }

    if (strcmp(cmd, "SPIN") == 0 || strcmp(cmd, "GIRO") == 0) {
        motor_drive_pattern(percent, 1.0f, 1.0f, 1.0f, "Giro eje");
        return;
    }

    if (strcmp(cmd, "CUSTOM") == 0 || strcmp(cmd, "RAW") == 0) {
        char *a1 = arg;
        char *a2 = strtok(NULL, " ");
        char *a3 = strtok(NULL, " ");
        if (a1 && a2 && a3) {
            float duty_m1 = clamp_percent(strtof(a1, NULL));
            float duty_m2 = clamp_percent(strtof(a2, NULL));
            float duty_m3 = clamp_percent(strtof(a3, NULL));
            ESP_LOGI(TAG, "Comando CUSTOM -> duty [%.1f, %.1f, %.1f]", duty_m1, duty_m2, duty_m3);
            motor_apply_duty_triplet(duty_m1, duty_m2, duty_m3);
        } else {
            ESP_LOGW(TAG, "CUSTOM requiere tres valores (m1 m2 m3)");
        }
        return;
    }

    if (strcmp(cmd, "PING") == 0) {
        ESP_LOGI(TAG, "PING recibido");
        return;
    }

    ESP_LOGW(TAG, "Comando desconocido: %s", cmd);
}

static void command_client_task(void *pvParameters)
{
    char rx_buffer[CMD_RX_BUFFER_LEN];
    char line_buffer[CMD_LINE_BUFFER_LEN];
    size_t line_len = 0;

    while (1) {
        struct sockaddr_in dest_addr = {
            .sin_family = AF_INET,
            .sin_port = htons(SERVER_PORT),
        };

        dest_addr.sin_addr.s_addr = inet_addr(SERVER_IP_STRING);
        if (dest_addr.sin_addr.s_addr == (in_addr_t)INADDR_NONE) {
            struct addrinfo hints = {
                .ai_family = AF_INET,
                .ai_socktype = SOCK_STREAM,
            };
            struct addrinfo *res = NULL;
            int err = getaddrinfo(SERVER_IP_STRING, NULL, &hints, &res);
            if (err == 0 && res != NULL) {
                struct sockaddr_in *addr = (struct sockaddr_in *)res->ai_addr;
                dest_addr.sin_addr = addr->sin_addr;
                freeaddrinfo(res);
            } else {
                if (res) {
                    freeaddrinfo(res);
                }
                ESP_LOGE(TAG, "IP/host invalido: %s (err=%d)", SERVER_IP_STRING, err);
                vTaskDelay(pdMS_TO_TICKS(SERVER_RECONNECT_DELAY_MS));
                continue;
            }
        }

        int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
        if (sock < 0) {
            ESP_LOGE(TAG, "No se pudo crear socket: errno %d", errno);
            vTaskDelay(pdMS_TO_TICKS(SERVER_RECONNECT_DELAY_MS));
            continue;
        }

        ESP_LOGI(TAG, "Conectando a %s:%d ...", SERVER_IP_STRING, SERVER_PORT);
        if (connect(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) != 0) {
            ESP_LOGW(TAG, "Fallo al conectar con el servidor: errno %d", errno);
            shutdown(sock, 0);
            close(sock);
            vTaskDelay(pdMS_TO_TICKS(SERVER_RECONNECT_DELAY_MS));
            continue;
        }

        ESP_LOGI(TAG, "Conectado al servidor de comandos");
        motor_stop();
        line_len = 0;

        while (1) {
            int len = recv(sock, rx_buffer, sizeof(rx_buffer) - 1, 0);
            if (len < 0) {
                ESP_LOGE(TAG, "Error al recibir datos: errno %d", errno);
                break;
            }
            if (len == 0) {
                ESP_LOGW(TAG, "Servidor cerró la conexión");
                break;
            }

            for (int i = 0; i < len; ++i) {
                char c = rx_buffer[i];
                if (c == '\r') {
                    continue;
                }
                if (c == '\n') {
                    if (line_len > 0) {
                        line_buffer[line_len] = '\0';
                        process_command_line(line_buffer);
                        line_len = 0;
                    }
                } else if (line_len < sizeof(line_buffer) - 1) {
                    line_buffer[line_len++] = c;
                }
            }
        }

        shutdown(sock, 0);
        close(sock);
        motor_stop();
        ESP_LOGI(TAG, "Reconectando al servidor en %d ms...", SERVER_RECONNECT_DELAY_MS);
        vTaskDelay(pdMS_TO_TICKS(SERVER_RECONNECT_DELAY_MS));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "==== AS5600 REMOTE CAR START ====");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_init_sta();

    AS5600_t encoder;
    BNO055_t imu;

    if (!as5600_init_bus(&encoder, AS5600_I2C_PORT, AS5600_I2C_SCL_PIN, AS5600_I2C_SDA_PIN, AS5600_I2C_FREQ_HZ)) {
        ESP_LOGE(TAG, "Fallo al iniciar bus I2C");
        return;
    }
    ESP_LOGI(TAG, "Bus I2C inicializado correctamente");

    bool analog_available = as5600_init_analog_encoders();
    if (!analog_available) {
        ESP_LOGW(TAG, "No se pudo inicializar los encoders analógicos (ADC)");
    } else {
        ESP_LOGI(TAG, "Encoders analógicos inicializados");
    }

    bool imu_available = (BNO055_Init(&imu, I2C_NUM_0, GPIO_NUM_14, GPIO_NUM_13, GPIO_NUM_NC) == BNO055_SUCCESS);
    ESP_LOGI(TAG, "IMU status: %s", imu_available ? "OK" : "FALLÓ");

    if (!as5600_calibrate_full_range(&encoder)) {
        ESP_LOGW(TAG, "No se pudo calibrar el rango completo, revisa el imán o conexiones");
    } else {
        ESP_LOGI(TAG, "Calibración completada (ventana 0..4095)");
    }

    AS5600_config_t conf = { .WORD = 0 };
    conf.PM   = AS5600_POWER_MODE_NOM;
    conf.HYST = AS5600_HYSTERESIS_2LSB;
    conf.OUTS = AS5600_OUTPUT_STAGE_ANALOG_FR;
    conf.PWMF = AS5600_PWM_FREQUENCY_115HZ;
    conf.SF   = AS5600_SLOW_FILTER_8X;
    conf.FTH  = AS5600_FF_THRESHOLD_6LSB;
    conf.WD   = AS5600_WATCHDOG_OFF;

    if (AS5600_Calibrate(&encoder, conf, 0x0000, 0x0FFF)) {
        ESP_LOGI(TAG, "Configuración CONF escrita y verificada correctamente");
    } else {
        ESP_LOGW(TAG, "Error al aplicar configuración CONF");
    }

    ESP_LOGI(TAG, "Inicializando motores...");

    if (bldc_init(&motor1, M1_PWM_GPIO, M1_REV_GPIO, MOTOR_PWM_FREQ_HZ,
                  0, MOTOR_PWM_RES_HZ, MOTOR_PWM_BOTTOM_DUTY, MOTOR_PWM_TOP_DUTY) != ESP_OK) {
        ESP_LOGE(TAG, "Fallo init motor 1");
        return;
    }

    if (bldc_init(&motor2, M2_PWM_GPIO, M2_REV_GPIO, MOTOR_PWM_FREQ_HZ,
                  0, MOTOR_PWM_RES_HZ, MOTOR_PWM_BOTTOM_DUTY, MOTOR_PWM_TOP_DUTY) != ESP_OK) {
        ESP_LOGE(TAG, "Fallo init motor 2");
        return;
    }

    if (bldc_init(&motor3, M3_PWM_GPIO, M3_REV_GPIO, MOTOR_PWM_FREQ_HZ,
                  0, MOTOR_PWM_RES_HZ, MOTOR_PWM_BOTTOM_DUTY, MOTOR_PWM_TOP_DUTY) != ESP_OK) {
        ESP_LOGE(TAG, "Fallo init motor 3");
        return;
    }

    if (bldc_enable(&motor1) != ESP_OK ||
        bldc_enable(&motor2) != ESP_OK ||
        bldc_enable(&motor3) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo habilitar MCPWM para todos los motores");
        return;
    }

    bldc_set_duty(&motor1, MOTOR_PWM_BOTTOM_DUTY);
    bldc_set_duty(&motor2, MOTOR_PWM_BOTTOM_DUTY);
    bldc_set_duty(&motor3, MOTOR_PWM_BOTTOM_DUTY);
    vTaskDelay(pdMS_TO_TICKS(3000));  // esperar a que el ESC arme
    motor_stop();

    xTaskCreate(command_client_task, "cmd_client", 4096, NULL, 5, NULL);

    float analog_deg[AS5600_ANALOG_COUNT] = {0};

    while (1) {
        uint8_t status = 0, agc = 0;
        uint16_t mag = 0, raw = 0;
        float deg = 0;
        float yaw = 0, pitch = 0, roll = 0;

        bool ok = true;

        ok &= as5600_get_status(&encoder, &status);
        ok &= as5600_get_agc(&encoder, &agc);
        ok &= as5600_get_magnitude(&encoder, &mag);
        ok &= as5600_get_raw_angle(&encoder, &raw);
        ok &= as5600_get_angle_deg(&encoder, &deg);

        if (!ok) {
            ESP_LOGE(TAG, "Error leyendo el AS5600 por I2C");
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        for (size_t i = 0; analog_available && i < AS5600_ANALOG_COUNT; ++i) {
            float adc_deg = analog_deg[i];
            if (as5600_read_analog_deg(i, &adc_deg)) {
                analog_deg[i] = adc_deg;
            } else {
                ESP_LOGW(TAG, "No se pudo leer encoder analógico %zu", i);
            }
        }

        if (imu_available) {
            BNO055_GetEulerAngles(&imu, &yaw, &pitch, &roll);
        }

        printf("STATUS=0x%02X  AGC=%3u  MAG=%4u  RAW=%4u  ANG=%.2f deg",
               status, agc, mag, raw, deg);
        for (size_t i = 0; analog_available && i < AS5600_ANALOG_COUNT; ++i) {
            printf("  ANA%zu=%.2f deg", i, analog_deg[i]);
        }
        if (imu_available) {
            printf("  IMU[YPR]=%.2f/%.2f/%.2f deg", yaw, pitch, roll);
        }
        printf("\n");

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
