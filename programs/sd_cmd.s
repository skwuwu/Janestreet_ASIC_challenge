; SD card host, native bus, command side: CLK and CMD. Runs with sd_dat.s on the other
; engine, which moves the data and pauses CLK with SIG0.
;
; CLK on uo0, CMD on uio0 (pull-up). CLK runs all the time. R0 = half period - 1: start
; at 400 kHz, then the host rewrites R0 for up to 7.5 MHz.
; Host words: {kind[15:14], 000000, 01, index[5:0]}, argument high, argument low.
;   kind 0  no response
;   kind 1  48-bit response: R1, R1b, R3, R6, R7
;   kind 2  136-bit response: R2
; RX words: the response as it came, 3 words, or 8 and the last byte; then 1 (CRC7 and
;   end bit good) or 0. R3 has no CRC, its 0 means nothing. No answer within 64 clocks:
;   the single word 0xFFFF. The host compares the index in the first word.
; CRC7 is added to commands. Eight clocks pass between a response and the next command.
.set HALF 75                            ; 400 kHz
.pin SCK 0 uo0
.pin CMD 1 uio0
.shift out=msb obits=16 in=msb ibits=16
.crc width=7 poly=0x09 residue=0 src=both
.lut C0 TICK SIG0 0b0100                ; time for a rising edge, and no pause
.reg R0 HALF-1
.reg R4 0xFFFF

        T=R0
idle:   WAIT TICK, SCK.out=0
low:    WAIT C0, SCK.out=1 -> idle if TXE
        PULL
        MOV R2, OSR
        CMD.out=1, MOV R3, #8
        CMD.oe=1
skip:   SHO                             ; the kind is not sent
        DEC R3
        -> skip if !Z
        ACC clr
        ACC on
        MOV R3, #40
cbit:   -> c1 if !OSRE
        WAIT !TXE, PULL
c1:     WAIT TICK, CMD.out=S, SCK.out=0, SHO
        WAIT C0, SCK.out=1, DEC R3
        -> cbit if !Z
        MOV R3, #7
crc:    WAIT TICK, CMD.out=A, SCK.out=0, ACC shift
        WAIT C0, SCK.out=1, DEC R3
        -> crc if !Z
        WAIT TICK, CMD.out=1, SCK.out=0 ; end bit
        WAIT C0, SCK.out=1
        MOV OSR, R2
        CLR R1
        MOV R3, #46
        SHO -> long if S
        -> resp if S
        WAIT TICK, CMD.oe=0, SCK.out=0 -> gap

long:   MOV R3, #7                      ; the first byte is not in the CRC
        MOV R1, #127
resp:   MOV R5, #66                     ; the CRC register is empty here
        WAIT TICK, CMD.oe=0, SCK.out=0
rw:     WAIT C0, SCK.out=1, DEC R5 -> rs if !CMD
        WAIT TICK, SCK.out=0 -> rw if !Z
        MOV ISR, R4                     ; no response
        WAIT !RXF, PUSH -> gap
rs:     SHI CMD
rb:     WAIT TICK, SCK.out=0, DEC R3
        WAIT C0, SCK.out=1, SHI CMD
        -> rp if ISRF
rn:     -> rb if !Z
        MOV R3, R1
        CLR R1
        XOR R3, #0
        -> last if Z
        ACC clr -> rb
rp:     WAIT !RXF, PUSH -> rn
last:   CLR R5 -> end if !CRCM
        MOV R5, #1
end:    WAIT TICK, SCK.out=0
        WAIT C0, SCK.out=1, SHI CMD
        -> put if I
        CLR R5                          ; no end bit
put:    WAIT !RXF, PUSH
        MOV ISR, R5
        WAIT !RXF, PUSH
gap:    MOV R3, #8
g1:     WAIT TICK, SCK.out=0, DEC R3
        WAIT C0, SCK.out=1 -> g1 if !Z
        -> idle
