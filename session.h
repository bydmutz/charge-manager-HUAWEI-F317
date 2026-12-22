#ifndef DM317_SESSION_H
#define DM317_SESSION_H
#include "manager.h"

/* Single owner, never clear on re-entry to the menu. */
typedef struct {
    dm_manager manager;
    uint32_t last_decision_ms;
    bool boot_checked, started, requested, evaluated;
} dm_session;

void dm_session_boot(dm_session *s);
void dm_session_start(dm_session *s);
void dm_session_stop(dm_session *s);
void dm_session_service(dm_session *s);
/* Supplied by the application. These return raw board data only. */
bool dm_app_ready(void);
bool dm_app_external(void);
unsigned dm_app_adc(unsigned selector);
#endif
