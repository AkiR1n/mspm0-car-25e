#include <errno.h>
#include <stdint.h>
#include <sys/stat.h>

#include "uart_console.h"

int _close(int file) {
    (void)file;
    errno = ENOSYS;
    return -1;
}

int _fstat(int file, struct stat *status) {
    (void)file;
    if (status == NULL) {
        errno = EINVAL;
        return -1;
    }
    status->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int file) {
    (void)file;
    return 1;
}

int _lseek(int file, int offset, int whence) {
    (void)file;
    (void)offset;
    (void)whence;
    return 0;
}

int _read(int file, char *buffer, int length) {
    (void)file;
    (void)buffer;
    (void)length;
    errno = ENOSYS;
    return -1;
}

int _write(int file, char *buffer, int length) {
    (void)file;
    if ((buffer == NULL) || (length < 0)) {
        errno = EINVAL;
        return -1;
    }
    UartConsole_Write((const uint8_t *)buffer, (uint32_t)length);
    return length;
}

int _getpid(void) { return 1; }

int _kill(int pid, int signal) {
    (void)pid;
    (void)signal;
    errno = EINVAL;
    return -1;
}
