void vTaskDelay(int); void vTaskDelete(void*); int xTaskCreatePinnedToCore(void(*)(void*), const char*, int, void*, int, void*, int);
