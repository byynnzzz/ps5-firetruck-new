#pragma once
/* 主機測試只需要回呼與使用者資料。 */
typedef struct {
    void (*callback)(void*);
    void* context;
} btstack_context_callback_registration_t;
void btstack_run_loop_execute_on_main_thread(btstack_context_callback_registration_t* callback);
