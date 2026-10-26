#include "fc_log.h"

#include "esp_rom_sys.h"

void fcLogWrite(const char *text)
{
    esp_rom_printf("%s", text);
}
