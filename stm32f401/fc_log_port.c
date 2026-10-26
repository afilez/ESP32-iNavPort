#include "fc_log.h"

int _write(int fd, const char *buf, int len);

void fcLogWrite(const char *text)
{
    int len = 0;
    while (text[len] != '\0') {
        len++;
    }
    _write(1, text, len);
}
