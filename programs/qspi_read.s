; Quad SPI flash, fast read quad I/O (0xEB, 1-4-4), SPI mode 0.
;
; IO0-IO3 on uio0-uio3, SCK on uo0, CS# on uo1.
; Host words, one byte each: number of bytes to read (1-255; more is cut to 8 bits),
; command, address (3 bytes), mode byte. Each byte read is one RX word.
; The command goes out on IO0 alone, everything after it on four pins.
; SCK period: 2 * HALF cycles, HALF >= 4 (7.5 MHz at 60 MHz).
; Small example; programs/qspi_flash.s does every command, longer transfers and polling.
.set HALF 4
.set DUMMY 4                    ; clocks between the mode byte and the data
.pin IO0 0 uio0
.pin IO1 1 uio1
.pin IO2 2 uio2
.pin IO3 3 uio3
.pin SCK 4 uo0
.pin CS  5 uo1 oinv             ; CS.out=1 selects: idle is high from the reset on
.shift out=msb obits=8 in=msb ibits=8
.wide 4
.buffer rx
.reg R0 HALF-1

start:  WAIT !TXE, PULL, T=R0
        MOV R1, OSR             ; bytes to read
        WAIT !TXE, PULL
        WAIT TICK, CS.out=1, IO0.oe=1
cmd:    WAIT TICK, IO0.out=S, SCK.out=0
        WAIT TICK, SCK.out=1, SHO -> cmd if !OSRL
        WAIT !TXE, PULL
        WIDE on
        MOV R2, #4
addr:   WAIT TICK, IO0.out=S, SCK.out=0         ; four pins from here on
        IO0.oe=1
        WAIT TICK, SCK.out=1, SHO -> addr if !OSRL
        DEC R2
        -> dummy if Z
        WAIT !TXE, PULL -> addr
dummy:  WAIT TICK, IO0.oe=0, SCK.out=0, MOV R2, #DUMMY
dclk:   WAIT TICK, SCK.out=1, DEC R2
        WAIT TICK, SCK.out=0 -> dclk if !Z
data:   WAIT TICK, SCK.out=1, SHI IO0 -> byte if ISRL
        WAIT TICK, SCK.out=0 -> data
byte:   WAIT !RXF, PUSH
        DEC R1
        WAIT TICK, SCK.out=0 -> data if !Z
        WAIT TICK, CS.out=0, WIDE off
        WAIT TICK
        WAIT TICK -> start
