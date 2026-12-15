#include "esp_err.h"
#include <stdint.h>
typedef struct { int x; } wifi_init_config_t;
#define WIFI_INIT_CONFIG_DEFAULT() { 0 }
typedef struct { struct { uint8_t ssid[32]; uint8_t ssid_len; uint8_t password[64]; uint8_t channel; uint8_t max_connection; int authmode; } ap; } wifi_config_t;
enum { WIFI_AUTH_WPA2_PSK = 3, WIFI_MODE_AP = 2, WIFI_IF_AP = 1 };
esp_err_t esp_wifi_init(const wifi_init_config_t*); esp_err_t esp_wifi_set_mode(int); esp_err_t esp_wifi_set_config(int, wifi_config_t*); esp_err_t esp_wifi_start(void);
