#include <stdio.h>
#include "../hw/platform.h"

void platformInit(void) {
    printf("Platform: " PLATFORM_ID "\n");
}
