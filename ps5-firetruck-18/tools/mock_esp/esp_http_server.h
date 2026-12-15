#include "esp_err.h"
#include <stddef.h>
typedef void* httpd_handle_t; typedef struct { int x; } httpd_req_t; typedef struct { int x; } httpd_config_t;
#define HTTPD_DEFAULT_CONFIG() { 0 }
#define HTTPD_RESP_USE_STRLEN -1
enum { HTTP_GET = 1 };
typedef struct { const char* uri; int method; esp_err_t (*handler)(httpd_req_t*); } httpd_uri_t;
esp_err_t httpd_resp_set_type(httpd_req_t*, const char*); esp_err_t httpd_resp_send(httpd_req_t*, const char*, long);
esp_err_t httpd_start(httpd_handle_t*, const httpd_config_t*); esp_err_t httpd_register_uri_handler(httpd_handle_t, const httpd_uri_t*);
