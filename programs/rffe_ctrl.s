; MIPI RFFE controller; SPMI uses the same sequences and frames (see the limit below).
;
; SCLK uo0, SDATA uio0. SDATA changes on rising and is sampled on falling edges.
; Host words for one sequence, pushed together:
;   {SA[3:0], command[7:0], 0000}, number of frames to write, number to read, then the
;   frames to write (address or data), one per word in the high byte
; The engine adds sequence start, odd parity and bus park.
; RX words: 0x00dd data, 0x01dd data with wrong parity (0x0100: no device answered),
;   then 0xFFFF when the bus is idle again.
; If the host stops inside a sequence for 2 ms the watchdog releases the bus.
; SPMI: no arbitration and no ACK bit, so only as the single controller of a version 1
; bus without devices that request it.
; SCLK half period HALF >= 6 cycles (5 MHz).
.set HALF 6
.set TIMEOUT 60000
.pin SCK 0 uo0
.pin SD 1 uio0
.shift out=msb obits=16 in=msb ibits=8
.crc width=1 poly=1 residue=0 src=both
.lut C0 SD ACC 0b0110                   ; odd parity is right
.buffer tx rx
.timeout TIMEOUT watchdog
.reg R0 HALF-1
.reg R5 0x0100

        SD.oe=1, ACC on
idle:   KICK -> idle if TXE
        PULL
        MOV R4, OSR
        WAIT !TXE, PULL
        MOV R1, OSR
        ADD R1, #1
        WAIT !TXE, PULL
        MOV R2, OSR, T=R0
        WAIT TICK, SD.out=1, MOV OSR, R4        ; sequence start: one clock high, one low
        WAIT TICK, MOV R3, #12
        WAIT TICK, SD.out=0
        WAIT TICK, ACC clr
wbit:   WAIT TICK, SCK.out=1, SD.out=S
        WAIT TICK, SCK.out=0, SHO
        DEC R3
        -> wbit if !Z
        WAIT TICK, SCK.out=1, SD.out=~A
        WAIT TICK, SCK.out=0, DEC R1
        MOV R3, #8 -> park if Z
        WAIT !TXE, PULL
        ACC clr -> wbit
park:   ADD R2, #0
        WAIT TICK, SCK.out=1, SD.out=0 -> read if !Z
        WAIT TICK, SCK.out=0 -> done

read:   WAIT TICK, SCK.out=0, SD.oe=0, ACC clr
rbit:   WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, SHI SD -> rbit if !ISRL
        WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0 -> good if C0
        XOR ISR, R5
good:   WAIT !RXF, PUSH
        DEC R2
        ACC clr -> rbit if !Z
        WAIT TICK, SCK.out=1            ; the device parks the bus
        WAIT TICK, SCK.out=0
        WAIT TICK, SD.oe=1
done:   WAIT TICK, ADD ISR, #-1
        WAIT TICK
        WAIT !RXF, PUSH -> idle
