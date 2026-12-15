#include <stdint.h>
typedef struct spi_dev* spi_device_handle_t;
#define SPI_TRANS_USE_TXDATA 1
#define SPI_TRANS_USE_RXDATA 2
typedef struct { uint32_t flags; size_t length; uint8_t tx_data[4]; uint8_t rx_data[4]; } spi_transaction_t;
typedef struct { int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num; } spi_bus_config_t;
typedef struct { int clock_speed_hz, mode, spics_io_num, queue_size; } spi_device_interface_config_t;
enum { SPI3_HOST = 2, SPI_DMA_DISABLED = 0 };
int spi_device_polling_transmit(spi_device_handle_t, spi_transaction_t*); int spi_bus_initialize(int,const spi_bus_config_t*,int); int spi_bus_add_device(int,const spi_device_interface_config_t*,spi_device_handle_t*);
