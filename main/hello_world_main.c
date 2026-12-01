#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#define WIFI_SSID       "IOT-LAB"
#define WIFI_PASSWORD   "LabESP32-2026"

#define MAX_AP_STATIONS 15
#define REGISTER_COUNT  4

#define ROLE_USER       0x00000000U
#define ROLE_ADMIN      0x00000001U

// ================= DEFINIÇÃO DOS PINOS (ESP32-S3) ===============a==
#define PIN_LED_RED     GPIO_NUM_4
#define PIN_LED_YELLOW  GPIO_NUM_5
#define PIN_LED_GREEN   GPIO_NUM_6
#define PIN_BUZZER      GPIO_NUM_7
#define PIN_SERVO       GPIO_NUM_18

static const char *TAG = "IOT_LAB";

// Modo do semáforo: 0 = Automático (ciclando), 1 = Manual (travado pelo Admin)
static volatile int semaforo_modo_manual = 0;

/* ---------- Lab memory ---------- */

typedef struct {
    uint32_t telemetry[REGISTER_COUNT];
    uint32_t privilege_word;
    bool maintenance_mode;
} lab_memory_t;

static lab_memory_t lab_state = {
    .privilege_word = ROLE_USER,
    .maintenance_mode = false
};

static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;

_Static_assert(
    offsetof(lab_memory_t, privilege_word) ==
    REGISTER_COUNT * sizeof(uint32_t),
    "Unexpected memory layout"
);

/* ---------- State access ---------- */

static uint32_t get_privilege(void)
{
    uint32_t role;
    portENTER_CRITICAL(&state_lock);
    role = lab_state.privilege_word;
    portEXIT_CRITICAL(&state_lock);
    return role;
}

static bool get_maintenance_mode(void)
{
    bool enabled;
    portENTER_CRITICAL(&state_lock);
    enabled = lab_state.maintenance_mode;
    portEXIT_CRITICAL(&state_lock);
    return enabled;
}

/* ---------- Hardware Initialization & Control ---------- */

static void hardware_init(void)
{
    // 1. Configura os 3 LEDs do Semáforo como Saída Digital
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_LED_RED) | (1ULL << PIN_LED_YELLOW) | (1ULL << PIN_LED_GREEN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    gpio_set_level(PIN_LED_RED, 1);
    gpio_set_level(PIN_LED_YELLOW, 0);
    gpio_set_level(PIN_LED_GREEN, 0);

    // 2. Configura PWM do SERVO MOTOR (Timer 0 - 50Hz com 13 bits = compatível com ESP32-S3)
    ledc_timer_config_t servo_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = LEDC_TIMER_0,
        .duty_resolution  = LEDC_TIMER_13_BIT, // 0 a 8191 (Corrige falha de divisor no S3)
        .freq_hz          = 50,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&servo_timer));

    ledc_channel_config_t servo_channel = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = LEDC_CHANNEL_0,
        .timer_sel      = LEDC_TIMER_0,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = PIN_SERVO,
        .duty           = 614, // 90 graus inicial (1.5ms em 13-bit)
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&servo_channel));

    // 3. Configura PWM do BUZZER (Timer 1 - 2000Hz para funcionar em Buzzer Passivo e Ativo)
    ledc_timer_config_t buzzer_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = LEDC_TIMER_1,
        .duty_resolution  = LEDC_TIMER_10_BIT, // 0 a 1023
        .freq_hz          = 2000,              // Tom de 2kHz audível
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&buzzer_timer));

    ledc_channel_config_t buzzer_channel = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = LEDC_CHANNEL_1,
        .timer_sel      = LEDC_TIMER_1,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = PIN_BUZZER,
        .duty           = 0, // Inicia mudo (0%)
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&buzzer_channel));
}

// Em 13-bits (8192 níveis a 50Hz / 20ms): 0.5ms = 205 | 2.5ms = 1024
static void servo_set_angle(int angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    uint32_t duty = 205 + ((angle * (1024 - 205)) / 180);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void buzzer_set_state(int state)
{
    // Se state=1, envia onda quadrada com 50% duty cycle (512 de 1023). Se 0, corta o som.
    uint32_t duty = state ? 512 : 0;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

/* ---------- Task do Semáforo Automático ---------- */

static void semaforo_task(void *arg)
{
    (void)arg;
    int etapa = 0;

    while (1) {
        if (!semaforo_modo_manual) {
            gpio_set_level(PIN_LED_RED,    etapa == 0 ? 1 : 0);
            gpio_set_level(PIN_LED_GREEN,  etapa == 1 ? 1 : 0);
            gpio_set_level(PIN_LED_YELLOW, etapa == 2 ? 1 : 0);

            if (etapa == 0) {
                vTaskDelay(pdMS_TO_TICKS(3000)); // 3s no Vermelho
                etapa = 1;
            } else if (etapa == 1) {
                vTaskDelay(pdMS_TO_TICKS(3000)); // 3s no Verde
                etapa = 2;
            } else {
                vTaskDelay(pdMS_TO_TICKS(1500)); // 1.5s no Amarelo
                etapa = 0;
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

/* ---------- HTTP request body ---------- */

static esp_err_t read_body(httpd_req_t *req, char *body, size_t capacity)
{
    if (req->content_len == 0 || req->content_len >= capacity) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }

    size_t received = 0;
    while (received < req->content_len) {
        int n = httpd_req_recv(req, body + received, req->content_len - received);
        if (n <= 0) return ESP_FAIL;
        received += (size_t)n;
    }
    body[received] = '\0';
    return ESP_OK;
}

/* ---------- FreeRTOS tasks ---------- */

static void heartbeat_task(void *arg)
{
    (void)arg;
    uint32_t counter = 0;
    while (1) {
        ESP_LOGI(TAG, "Sistema ativo | ciclo: %" PRIu32, ++counter);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

static void monitor_task(void *arg)
{
    (void)arg;
    while (1) {
        ESP_LOGI(
            "MONITOR",
            "Memoria livre: %" PRIu32 " bytes | privilegio: %s",
            esp_get_free_heap_size(),
            get_privilege() == ROLE_ADMIN ? "ADMIN" : "USER"
        );
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

/* ---------- Wi-Fi events & SoftAP ---------- */

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;

    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *event = event_data;
        ESP_LOGI(TAG, "Cliente conectado | AID: %d", event->aid);
    }
    if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *event = event_data;
        ESP_LOGI(TAG, "Cliente desconectado | AID: %d", event->aid);
    }
}

static void wifi_init_softap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_SSID,
            .ssid_len = sizeof(WIFI_SSID) - 1,
            .channel = 1,
            .password = WIFI_PASSWORD,
            .max_connection = MAX_AP_STATIONS,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = { .capable = true, .required = false }
        }
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Rede iniciada: %s | Servidor: http://192.168.4.1", WIFI_SSID);
}

/* ---------- Páginas HTML Embarcadas ---------- */

static const char *HTML_PUBLICO =
    "<!DOCTYPE html><html lang='pt-BR'><head><meta charset='UTF-8'>"
    "<meta name='viewport' content='width=device-width, initial-scale=1.0'>"
    "<title>IoT Security Lab - ESP32-S3</title>"
    "<style>"
    "body{font-family:sans-serif;background:#121212;color:#eee;text-align:center;padding:15px;}"
    ".card{background:#1e1e1e;border:1px solid #333;border-radius:10px;padding:15px;margin:15px auto;max-width:420px;}"
    "button{padding:10px 16px;margin:5px;border:none;border-radius:6px;cursor:pointer;font-weight:bold;color:#fff;}"
    ".btn-blue{background:#1976d2;} .btn-off{background:#555;}"
    "a{color:#64b5f6;text-decoration:none;display:inline-block;margin:6px 0;font-size:14px;}"
    "#respLog{color:#69f0ae;font-size:13px;min-height:18px;}"
    "</style></head><body>"
    "<h1>IoT Security Lab</h1>"
    "<p id='respLog'>Pronto para enviar comandos.</p>"

    "<div class='card'>"
    "  <h3>Controle do Buzzer (Pino 7)</h3>"
    "  <button class='btn-blue' onclick='sendCmd(\"/api/buzzer?state=1\", \"Buzzer Ligado!\")'>Tocar Buzzer</button>"
    "  <button class='btn-off' onclick='sendCmd(\"/api/buzzer?state=0\", \"Buzzer Desligado!\")'>Silenciar</button>"
    "</div>"

    "<div class='card'>"
    "  <h3>Controle do Servo Motor (Pino 18)</h3>"
    "  <input type='range' min='0' max='180' value='90' id='sRange' oninput='sVal.innerText=this.value' onchange='setS(this.value)'>"
    "  <p>Angulo: <span id='sVal'>90</span>&deg;</p>"
    "  <button class='btn-off' onclick='setS(0)'>0&deg;</button>"
    "  <button class='btn-off' onclick='setS(90)'>90&deg;</button>"
    "  <button class='btn-off' onclick='setS(180)'>180&deg;</button>"
    "</div>"

    "<div class='card'>"
    "  <h3>Servicos e Administracao</h3>"
    "  <a href='/admin'>Painel Administrativo do Semaforo (/admin)</a><br>"
    "  <a href='/status'>Status do dispositivo (/status)</a><br>"
    "  <a href='/admin/clients'>Dispositivos conectados (/admin/clients)</a>"
    "</div>"

    "<script>"
    "function sendCmd(url, msg){"
    "  fetch(url).then(r => { document.getElementById('respLog').innerText = r.ok ? msg : 'Erro HTTP ' + r.status; })"
    "            .catch(e => { document.getElementById('respLog').innerText = 'Falha de conexao'; });"
    "}"
    "function setS(a){"
    "  document.getElementById('sRange').value=a;"
    "  document.getElementById('sVal').innerText=a;"
    "  sendCmd('/api/servo?angle='+a, 'Servo movido para ' + a + ' graus!');"
    "}"
    "</script></body></html>";

static const char *HTML_ADMIN_SEMAFORO =
    "<!DOCTYPE html><html lang='pt-BR'><head><meta charset='UTF-8'>"
    "<meta name='viewport' content='width=device-width, initial-scale=1.0'>"
    "<title>Admin Semaforo - ESP32-S3</title>"
    "<style>"
    "body{font-family:sans-serif;background:#121212;color:#eee;text-align:center;padding:15px;}"
    ".card{background:#1e1e1e;border:1px solid #388e3c;border-radius:10px;padding:15px;margin:15px auto;max-width:420px;}"
    "button{padding:10px 16px;margin:5px;border:none;border-radius:6px;cursor:pointer;font-weight:bold;color:#fff;}"
    ".btn-red{background:#d32f2f;} .btn-yellow{background:#fbc02d;color:#000;} .btn-green{background:#388e3c;} .btn-blue{background:#1976d2;} .btn-off{background:#555;}"
    "a{color:#64b5f6;text-decoration:none;}"
    "</style></head><body>"
    "<h2>Painel Administrativo (ROLE_ADMIN = 1)</h2>"
    "<div class='card'>"
    "  <h3>Controle do Semaforo (Pinos 4, 5, 6)</h3>"
    "  <button class='btn-blue' onclick='fetch(\"/api/semaforo?color=auto\")'>Modo Automatico (Ciclar)</button><br>"
    "  <button class='btn-red' onclick='fetch(\"/api/semaforo?color=red\")'>Travar Vermelho</button>"
    "  <button class='btn-yellow' onclick='fetch(\"/api/semaforo?color=yellow\")'>Travar Amarelo</button>"
    "  <button class='btn-green' onclick='fetch(\"/api/semaforo?color=green\")'>Travar Verde</button>"
    "  <button class='btn-off' onclick='fetch(\"/api/semaforo?color=off\")'>Desligar Tudo</button>"
    "</div>"
    "<p><a href='/'>&larr; Voltar ao Painel Principal</a></p>"
    "</body></html>";

static const char *HTML_403_BLOQUEADO =
    "<!DOCTYPE html><html lang='pt-BR'><head><meta charset='UTF-8'>"
    "<meta name='viewport' content='width=device-width, initial-scale=1.0'>"
    "<title>403 Acesso Negado</title>"
    "<style>body{font-family:sans-serif;background:#121212;color:#ff5252;text-align:center;padding:40px;}"
    ".box{background:#1e1e1e;border:1px solid #d32f2f;padding:20px;border-radius:8px;max-width:420px;margin:auto;}"
    "a{color:#eee;}</style></head><body>"
    "<div class='box'>"
    "  <h2>Erro 403 - Acesso Restrito</h2>"
    "  <p style='color:#ccc;'>As configuracoes do semaforo exigem <b>ROLE_ADMIN (Nivel 1)</b> ativo na memoria do ESP32.</p>"
    "  <p><a href='/'>Voltar ao Painel Principal</a></p>"
    "</div></body></html>";

/* ---------- HTTP Handlers ---------- */

static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, HTML_PUBLICO, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t admin_page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    if (get_privilege() != ROLE_ADMIN) {
        ESP_LOGW(TAG, "SECURITY: unauthorized attempt to access /admin");
        httpd_resp_set_status(req, "403 Forbidden");
        return httpd_resp_send(req, HTML_403_BLOQUEADO, HTTPD_RESP_USE_STRLEN);
    }
    return httpd_resp_send(req, HTML_ADMIN_SEMAFORO, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t buzzer_get_handler(httpd_req_t *req)
{
    char query[64];
    char state_str[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "state", state_str, sizeof(state_str)) == ESP_OK) {
            int state = atoi(state_str);
            buzzer_set_state(state);
            ESP_LOGI(TAG, "Buzzer acionado: %d", state);
            return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
        }
    }
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid state");
}

static esp_err_t servo_get_handler(httpd_req_t *req)
{
    char query[64];
    char angle_str[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "angle", angle_str, sizeof(angle_str)) == ESP_OK) {
            int angle = atoi(angle_str);
            servo_set_angle(angle);
            ESP_LOGI(TAG, "Servo movido para: %d graus", angle);
            return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
        }
    }
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid angle");
}

static esp_err_t semaforo_get_handler(httpd_req_t *req)
{
    if (get_privilege() != ROLE_ADMIN) {
        ESP_LOGW(TAG, "SECURITY: unauthorized attempt to control semaphore API");
        httpd_resp_set_status(req, "403 Forbidden");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"error\":\"forbidden\",\"required_role\":\"ADMIN\"}", HTTPD_RESP_USE_STRLEN);
    }

    char query[64];
    char color_str[16] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "color", color_str, sizeof(color_str)) == ESP_OK) {
            if (strcmp(color_str, "auto") == 0) {
                semaforo_modo_manual = 0;
            } else {
                semaforo_modo_manual = 1;
                gpio_set_level(PIN_LED_RED,    strcmp(color_str, "red") == 0 ? 1 : 0);
                gpio_set_level(PIN_LED_YELLOW, strcmp(color_str, "yellow") == 0 ? 1 : 0);
                gpio_set_level(PIN_LED_GREEN,  strcmp(color_str, "green") == 0 ? 1 : 0);
            }
            ESP_LOGW(TAG, "ADMIN ACTION | semaforo=%s", color_str);
            return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
        }
    }
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid color");
}

/* ---------- Demais Endpoints do Lab ---------- */

static esp_err_t status_handler(httpd_req_t *req)
{
    wifi_sta_list_t stations = {0};
    int clients = (esp_wifi_ap_get_sta_list(&stations) == ESP_OK) ? stations.num : -1;

    char response[200];
    snprintf(
        response, sizeof(response),
        "{\"free_heap_bytes\":%" PRIu32 ",\"connected_clients\":%d,\"max_connections\":%d,\"privilege\":\"%s\",\"maintenance_mode\":%s}",
        esp_get_free_heap_size(), clients, MAX_AP_STATIONS,
        get_privilege() == ROLE_ADMIN ? "ADMIN" : "USER",
        get_maintenance_mode() ? "true" : "false"
    );
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t vulnerable_register_handler(httpd_req_t *req)
{
    char body[64] = {0};
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;

    int index = -1;
    uint32_t value = 0;
    if (sscanf(body, "index=%d&value=%" SCNu32, &index, &value) != 2) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid parameters");
    }

    if (index < 0 || index > REGISTER_COUNT) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Index out of range");
    }

    size_t offset = offsetof(lab_memory_t, telemetry) + (size_t)index * sizeof(value);
    if (offset + sizeof(value) > sizeof(lab_state)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid memory region");
    }

    portENTER_CRITICAL(&state_lock);
    memcpy((unsigned char *)&lab_state + offset, &value, sizeof(value));
    uint32_t privilege = lab_state.privilege_word;
    portEXIT_CRITICAL(&state_lock);

    ESP_LOGW(TAG, "SECURITY EVENT: memory write | index=%d | value=0x%08" PRIX32, index, value);

    char response[128];
    snprintf(response, sizeof(response), "{\"accepted\":true,\"privilege\":\"%s\"}", privilege == ROLE_ADMIN ? "ADMIN" : "USER");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t enviar_resposta_com_cors(httpd_req_t *req, const char *content)
{
    // Libera o CORS para qualquer origem poder acessar o ESP32
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, content, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t admin_maintenance_handler(httpd_req_t *req)
{
    if (get_privilege() != ROLE_ADMIN) {
        httpd_resp_set_status(req, "403 Forbidden");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"error\":\"forbidden\",\"required_role\":\"ADMIN\"}", HTTPD_RESP_USE_STRLEN);
    }

    char body[32] = {0};
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;

    bool enabled;
    if (strcmp(body, "enabled=1") == 0) enabled = true;
    else if (strcmp(body, "enabled=0") == 0) enabled = false;
    else return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid value");

    portENTER_CRITICAL(&state_lock);
    lab_state.maintenance_mode = enabled;
    portEXIT_CRITICAL(&state_lock);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, enabled ? "{\"success\":true,\"maintenance_mode\":true}" : "{\"success\":true,\"maintenance_mode\":false}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t admin_clients_handler(httpd_req_t *req)
{
    if (get_privilege() != ROLE_ADMIN) {
        httpd_resp_set_status(req, "403 Forbidden");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"error\":\"forbidden\",\"required_role\":\"ADMIN\"}", HTTPD_RESP_USE_STRLEN);
    }

    wifi_sta_list_t stations = {0};
    if (esp_wifi_ap_get_sta_list(&stations) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not retrieve Wi-Fi clients");
    }

    char response[1800];
    int used = snprintf(response, sizeof(response), "{\"count\":%d,\"max_allowed\":%d,\"clients\":[", stations.num, MAX_AP_STATIONS);
    for (int i = 0; i < stations.num; i++) {
        const wifi_sta_info_t *client = &stations.sta[i];
        used += snprintf(response + used, sizeof(response) - used, "%s{\"number\":%d,\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"rssi_dbm\":%d}",
            i == 0 ? "" : ",", i + 1, client->mac[0], client->mac[1], client->mac[2], client->mac[3], client->mac[4], client->mac[5], client->rssi);
    }
    used += snprintf(response + used, sizeof(response) - used, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, used);
}

/* ---------- HTTP Server ---------- */

static void start_webserver(void)
{
    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers >= 12;
    config.lru_purge_enable = true;

    ESP_ERROR_CHECK(httpd_start(&server, &config));

    httpd_uri_t uris[] = {
        { .uri = "/",                  .method = HTTP_GET,  .handler = root_handler },
        { .uri = "/admin",             .method = HTTP_GET,  .handler = admin_page_handler },
        { .uri = "/api/buzzer",        .method = HTTP_GET,  .handler = buzzer_get_handler },
        { .uri = "/api/servo",         .method = HTTP_GET,  .handler = servo_get_handler },
        { .uri = "/api/semaforo",      .method = HTTP_GET,  .handler = semaforo_get_handler },
        { .uri = "/status",            .method = HTTP_GET,  .handler = status_handler },
        { .uri = "/debug/register",    .method = HTTP_POST, .handler = vulnerable_register_handler },
        { .uri = "/admin/maintenance", .method = HTTP_POST, .handler = admin_maintenance_handler },
        { .uri = "/admin/clients",     .method = HTTP_GET,  .handler = admin_clients_handler }
    };

    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &uris[i]));
    }
}

/* ---------- Application ---------- */

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    hardware_init();
    wifi_init_softap();
    start_webserver();

    xTaskCreate(semaforo_task,  "semaforo",  2048, NULL, 2, NULL);
    xTaskCreate(heartbeat_task, "heartbeat", 3072, NULL, 2, NULL);
    xTaskCreate(monitor_task,   "monitor",   3072, NULL, 1, NULL);
}