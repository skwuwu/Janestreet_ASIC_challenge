; SD card host, native bus, data side: one or four data lines. Runs with sd_cmd.s on the
; other engine and follows its CLK. SIG0 pauses CLK while the host is slow.
;
; DAT0-DAT3 on uio4-uio7 (pull-ups), CLK is uo0.
; Host word: {kind[15:14], four lines[13], 0, n[11:0]}, n = words with the CRC: a
; 512-byte block has 257 on one line (CRC16) and 260 on four (a CRC16 for each line).
;   kind 0  read a block. Queue it before the command. RX: n words, then 1 CRC16 good
;           (one line), 0 bad, 2 not checked (four lines: the host does), 4 no end bit
;   kind 1  write a block, n words follow. Queue it after the response. RX: 5 accepted,
;           0xB CRC error, 0xD write error, sent when the card is no longer busy
;   kind 2  wait until the card is not busy (R1b). RX: 1
;   any     8: nothing happened in time (250 ms, busy 500 ms)
; Several blocks can be queued. Lines change 4 cycles after CLK rises, which gives hold
; time, and are sampled at the rising edge.
.set UNIT 15000000
.set BUSYN 2
.pin D0 0 uio4
.pin D1 1 uio5
.pin D2 2 uio6
.pin D3 3 uio7
.pin CK 4 uo0 in
.shift out=msb obits=16 in=msb ibits=16
.crc width=16 poly=0x1021 residue=0 src=in
.wide 4
.buffer tx rx
.timeout UNIT
.reg R2 0x0FFF
.reg R4 0xFFFF

idle:   -> job if !TXE
        SIG clear 0
job:    WAIT !TXE, PULL
        WIDE off
        MOV R1, OSR
        AND R1, R2
        SHO -> bjob if S
        SHO -> wr if S

        KICK                            ; ------------------------------ read
        CLR R3 -> r1 if !S
        WIDE on
        MOV R3, #1
r1:     ACC clr
        ACC on
        SIG clear 0
rst:    WAIT rise(CK) -> to if TMO
        -> rst if D0
rd:     WAIT rise(CK), SHI D0 -> rf if ISRL
        -> rd
rf:     DEC R1 -> rh if RXF
        PUSH -> rd if !Z
        -> rend
rh:     SIG set 0
        WAIT !RXF, PUSH
        SIG clear 0 -> rd if !Z
rend:   WAIT rise(CK)
        MOV R5, #4 -> rput if !D0       ; no end bit
        XOR R3, #0
        MOV R5, #2 -> rput if !Z
        CLR R5 -> rput if !CRCM
        MOV R5, #1
rput:   SIG set 0                       ; the next block may start in two clocks
        MOV ISR, R5
        WAIT !RXF, PUSH -> idle

wr:     -> w1 if !S                     ; ------------------------------ write
        WIDE on
w1:     MOV OSR, R4
        D0.out=S, ADD R1, #1
        D0.oe=1, CLR OSR
        SIG clear 0
        WAIT rise(CK), D0.out=S         ; start bit
wx:     DEC R1 -> wh if TXE
        -> wend if Z
        PULL -> wl
wh:     SIG set 0 -> wend if Z
        WAIT !TXE, PULL
        SIG clear 0
wl:     WAIT rise(CK), D0.out=S, SHO -> wx if OSRL
        -> wl
wend:   SIG clear 0
        MOV OSR, R4
        WAIT rise(CK), D0.out=S         ; end bit
        WAIT rise(CK), D0.oe=0
        WIDE off
        KICK
st:     WAIT rise(CK) -> to if TMO      ; CRC status: 0, three bits, 1
        -> st if D0
        MOV R3, #4
sb:     WAIT rise(CK), SHI D0
        DEC R3
        -> sb if !Z
busy:   MOV R3, #BUSYN
        KICK
bz:     WAIT rise(CK) -> tb if TMO
        -> bz if !D0
        WAIT !RXF, PUSH -> idle
tb:     DEC R3
        KICK -> bz if !Z
to:     MOV ISR, #8
        WAIT !RXF, PUSH -> idle
bjob:   SIG clear 0
        MOV ISR, #1 -> busy
