#ifndef SOFTAP_PORTAL_H_
#define SOFTAP_PORTAL_H_

#include <stdbool.h>

/**
 * @brief Initialize SoftAP web configuration portal subsystem (does not start AP yet).
 */
int softap_portal_init(void);

/**
 * @brief Start Wi-Fi SoftAP (192.168.4.1) and HTTP configuration server.
 */
int softap_portal_start(void);

/**
 * @brief Stop Wi-Fi SoftAP and DHCPv4 server to return full radio airtime to BLE.
 */
int softap_portal_stop(void);

/**
 * @brief Toggle SoftAP configuration portal on/off.
 */
void softap_portal_toggle(void);

/**
 * @brief Return true if SoftAP portal is currently active.
 */
bool softap_portal_is_active(void);

#endif /* SOFTAP_PORTAL_H_ */
