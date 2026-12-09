#ifndef APP_H
#define APP_H

typedef enum {
    APP_STATE_INIT = 0,
    APP_STATE_IDLE,
    APP_STATE_ACTIVE,
    APP_STATE_LOW_BATTERY,
    APP_STATE_ERROR
} app_state_t;

void        app_init(void);
void        app_process(void);
void        app_set_state(app_state_t state);
app_state_t app_get_state(void);

#endif /* APP_H */
