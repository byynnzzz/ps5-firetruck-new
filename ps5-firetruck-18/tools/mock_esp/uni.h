#include <stdint.h>
#include <stdbool.h>
#define ARG_UNUSED(x) (void)(x)
#define logi(...) printf(__VA_ARGS__)
typedef uint8_t bd_addr_t[6];
typedef int uni_error_t;
#define UNI_ERROR_SUCCESS 0
typedef struct { int32_t axis_x, axis_y, axis_rx, axis_ry; uint16_t buttons; uint8_t dpad; } uni_gamepad_t;
enum { UNI_CONTROLLER_CLASS_GAMEPAD = 1 };
typedef struct { int klass; uni_gamepad_t gamepad; } uni_controller_t;
struct uni_hid_device_s;
typedef struct { void (*set_lightbar_color)(struct uni_hid_device_s*, uint8_t, uint8_t, uint8_t); void (*play_dual_rumble)(struct uni_hid_device_s*, uint16_t, uint16_t, uint8_t, uint8_t); } rp_t;
typedef struct uni_hid_device_s { rp_t report_parser; } uni_hid_device_t;
#define BUTTON_A 1
#define BUTTON_B 2
#define BUTTON_X 4
#define BUTTON_Y 8
#define BUTTON_SHOULDER_L 16
#define BUTTON_SHOULDER_R 32
#define BUTTON_THUMB_R 64
typedef int uni_property_idx_t; typedef struct { int x; } uni_property_t; typedef int uni_platform_oob_event_t;
struct uni_platform { const char* name; void (*init)(int, const char**); void (*on_init_complete)(void);
 uni_error_t (*on_device_discovered)(bd_addr_t, const char*, uint16_t, uint8_t); void (*on_device_connected)(uni_hid_device_t*);
 void (*on_device_disconnected)(uni_hid_device_t*); uni_error_t (*on_device_ready)(uni_hid_device_t*);
 void (*on_oob_event)(uni_platform_oob_event_t, void*); void (*on_controller_data)(uni_hid_device_t*, uni_controller_t*);
 const uni_property_t* (*get_property)(uni_property_idx_t); };
void uni_bt_start_scanning_and_autoconnect_unsafe(void); void uni_bt_allow_incoming_connections(bool); void uni_bt_list_keys_unsafe(void);
void uni_bt_stop_scanning_safe(void); void uni_bt_start_scanning_and_autoconnect_safe(void);
