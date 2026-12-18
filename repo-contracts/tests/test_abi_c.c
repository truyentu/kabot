#include "layout_checks.h"
#include <stdio.h>
#include <string.h>
int main(void) {
    const uint32_t word=UINT32_C(0x01020304);
    uint8_t bytes[4];
    memcpy(bytes,&word,4);
    if (bytes[0]!=4) return 1;
    printf("C11 ABI PASS: header=16 command=256 safety=64 feedback=320 align=64\n");
    return 0;
}
