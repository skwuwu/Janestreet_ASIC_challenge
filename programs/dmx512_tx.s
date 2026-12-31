; DMX512-A transmitter, 250 kbit/s, 8N2, through an RS-485 driver: data on uo0,
; driver enable on uo1. To receive DMX512, use uart_rx.s with BIT_DIV 239: a break
; arrives as the word 0x000 (framing error).
; Host words: {break[8], byte[7:0]}. break = 1 sends break and mark-after-break
; first; the byte is then the start code. The line is idle (high) while the FIFO is
; empty, which the standard allows between slots for up to a second.
.set BIT 240
.set BREAK 5760                         ; 96 us (at least 92)
.set MAB 780                            ; 13 us (at least 12)
.pin TX 0 uo0
.pin DE 1 uo1
.shift out=lsb obits=9
.reg R0 BIT-1
.reg R1 BREAK-1
.reg R2 MAB-1
.reg R4 0x100

        TX.out=1, DE.out=1
idle:   WAIT !TXE, PULL
        MOV R3, OSR
        AND R3, R4
        -> byte if Z
        TX.out=0, T=R1
        WAIT TICK, TX.out=1, T=R2
        WAIT TICK
byte:   TX.out=0, T=R0
bit:    WAIT TICK, TX.out=S, SHO
        -> bit if !OSRL                 ; eight data bits
        WAIT TICK, TX.out=1
        WAIT TICK
        WAIT TICK -> idle
