#include <stdint.h>
#include <stddef.h>
typedef int uart_port_t; enum {UART_NUM_2=2, UART_DATA_8_BITS, UART_PARITY_DISABLE, UART_STOP_BITS_1, UART_HW_FLOWCTRL_DISABLE, UART_SCLK_DEFAULT, UART_PIN_NO_CHANGE=-1};
typedef struct { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, source_clk; } uart_config_t;
int uart_driver_install(int,int,int,int,void*,int); int uart_param_config(int,const uart_config_t*); int uart_set_pin(int,int,int,int,int);
int uart_write_bytes(int,const void*,size_t); int uart_read_bytes(int,void*,uint32_t,uint32_t);
