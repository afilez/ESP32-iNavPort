/*
 * ESP-IDF application entry point.
 *
 * FC_C6_GY87 and FC_S3_GY87 are the ESP-IDF TARGETs.  The former bridge
 * application loop and the bare-metal STM32 bridge entry point were removed
 * together with the BRG targets, so app_main() hands control straight to
 * fcMain().
 */

#include "platform_def.h"
#include "target_config.h"

#if defined(TARGET_FC_APP)
void fcMain(void);
#endif

#if defined(TARGET_ESP32C6) || defined(TARGET_ESP32S3)
void app_main(void)
{
#if defined(TARGET_FC_APP)
    fcMain();
#endif
}
#endif
