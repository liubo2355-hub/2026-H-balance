--entry_point=task_test
MEMORY {
    FLASH (RX) : origin=0x00010000 length=0x10000
    RAM (RWX) : origin=0x20200000 length=0x10000
}
SECTIONS {
    .text : {} > FLASH
    .const : {} > FLASH
    .cinit : {} > FLASH
    .bss : {} > RAM
    .data : {} > RAM
    .stack : {} > RAM
}
