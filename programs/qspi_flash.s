; Serial NOR flash controller, single and quad, SPI mode 0. The host describes each
; transaction as a list of segments, so every command format (1-1-1, 1-1-4, 1-4-4,
; 4-4-4) and address length works without a change here.
;
; IO0-IO3 on uio0-uio3, SCK on uo0, CS# on uo1. IO2 and IO3 need pull-ups (WP#, HOLD#).
; Segment word: {kind[15:14], quad[13], last[12], n[11:0]}. CS# falls before the first
; segment of a transaction and rises after the one marked last.
;   kind 0  write n clocks: one bit (quad: four) per clock, from the words that follow,
;           two bytes each, high byte first
;   kind 1  read n clocks: 16 bits per RX word, a shorter last word is right-aligned
;   kind 2  n dummy clocks, pins released
;   kind 3  poll: read a status register until (status & n[7:0]) = 0. The next word is
;           the time limit in units of 10 ms. RX word: the last two status bytes. At the
;           limit F0 is set, CS# rises and the engine ignores the rest until a restart.
; SCK pauses high while a FIFO is empty or full. If the host leaves a transaction
; unfinished for 20 ms, the watchdog stops the engine and CS# rises.
; SCK period: 2 * HALF cycles, HALF >= 4 (7.5 MHz at 60 MHz).
.set HALF 4
.set UNIT 600000
.pin IO0 0 uio0
.pin IO1 1 uio1
.pin IO2 2 uio2
.pin IO3 3 uio3
.pin SCK 4 uo0
.pin CS  5 uo1 oinv             ; CS.out=1 selects: idle is high from the reset on
.shift out=msb obits=16 in=msb ibits=16
.wide 4
.buffer tx rx
.timeout UNIT watchdog
.reg R0 HALF-1
.reg R3 0x1000
.reg R4 0x0FFF

idle:   KICK -> idle if TXE
        PULL, T=R0
        MOV R2, OSR
        WAIT TICK, CS.out=1 -> dec
seg:    WAIT !TXE, PULL
        MOV R2, OSR
dec:    WIDE off                ; SHO below must move single bits
        MOV R1, R2
        AND R1, R4
        SHO -> k23 if S
        SHO -> rd if S

        -> w1 if !S             ; ------------------------------ write
        WIDE on
w1:     WAIT !TXE, PULL
        IO0.oe=1
wa:     WAIT TICK, IO0.out=S, SCK.out=0, DEC R1
        WAIT TICK, SCK.out=1, SHO -> end if Z
        KICK -> wa if !OSRE
        WAIT !TXE, PULL -> wa

rd:     -> ra if !S             ; ------------------------------ read
        WIDE on
ra:     WAIT TICK, IO0.oe=0, SCK.out=0, DEC R1
        WAIT TICK, SCK.out=1
        SHI IO1 -> full if ISRL ; IO1 alone, or the group of four
        -> ra if !Z
        WAIT !RXF, PUSH -> end
full:   WAIT !RXF, PUSH
        KICK -> ra if !Z
        -> end

k23:    SHO -> poll if S        ; ------------------------------ dummy clocks
        -> da if !S
        WIDE on
da:     WAIT TICK, IO0.oe=0, SCK.out=0, DEC R1
        WAIT TICK, SCK.out=1 -> da if !Z

end:    AND R2, R3
        KICK -> seg if Z
        WAIT TICK, IO0.oe=0, SCK.out=0
        WAIT TICK, CS.out=0
        WAIT TICK -> idle

poll:   -> p1 if !S             ; ------------------------------ poll
        WIDE on
p1:     WAIT !TXE, PULL         ; the limit stays in the OSR
        KICK
pa:     WAIT TICK, IO0.oe=0, SCK.out=0
        WAIT TICK, SCK.out=1
        SHI IO1 -> pa if !ISRL
        MOV R5, ISR
        AND R5, R1
        -> pok if Z
        -> pnx if !TMO
        DEC OSR
        KICK -> late if Z
pnx:    CLR ISR -> pa
pok:    WAIT !RXF, PUSH -> end
late:   FLAG set 0
        WAIT !RXF, PUSH
        WAIT TICK, SCK.out=0
        WAIT TICK, CS.out=0
halt:   KICK -> halt
