; SMBus target with PEC. SDA uio0, SCL uio1, open-drain. R0 = own address << 1.
; RX words: 0x100 | address byte when addressed, 0x200 | byte for every received byte
;   (the first one is the command; the PEC is not sent up), then at the STOP a result:
;   0 good, else 0x01 bad PEC, 0x02 too many bytes, 0x04 too few, 0x08 timeout,
;   0x10 block length missing, 0x20 PEC missing, 0x40 command refused.
;   Act on a write only after result 0. A new 0x1xx word without a result before it
;   means a repeated START.
; Host words, only as an answer to an RX word (SCL is held low until they arrive):
;   after the command: 0x80 | 0x40 refuse | 0x20 a PEC follows the data | 0x10 the next
;     byte is a block length | number of data bytes (0-15, 0 with 0x10).
;     For a read command: 0x80.
;   after an address with R/W = 1: {data[15:8], flags}: 0x20 send the PEC instead of
;     data, 0x08 last word. At most four words at a time.
; A wrong PEC and bytes beyond the announced length get a NACK. If SCL is low, or a bit
; high, for TIMEOUT, the engine releases both lines and waits for the next START.
; R1 = delay from SCL low to an SDA change, and from there to the end of stretching.
.set ADDR 0x42
.set T_HOLD 20                          ; 350 ns
.set TIMEOUT 26 * 60000                 ; 26 ms; SMBus: 25 to 35 ms
.pin SDA 0 uio0 filter=4
.pin SCL 1 uio1 filter=2
.pin SCLN 2 uio1 in filter=2 inv
.shift out=msb obits=16 fill=1 in=msb ibits=16
.crc width=8 poly=0x07 residue=0 src=both
.buffer rx
.timeout TIMEOUT watchdog
.trap TMO -> late
.lut C0 edge(SDA) SCL 0b1000            ; START or STOP
.lut C1 edge(SDA) SCL 0b1101            ; START, STOP or SCL low
.reg R0 ADDR << 1
.reg R1 T_HOLD

        SDA.out=0, SCL.out=0, ACC on
idle0:  TRAP on
idle:   SDA.oe=0, SCL.oe=0, KICK -> idle if !C0
        CLR R4 -> idle if SDA           ; a STOP
        CLR R5
        ACC clr
start:  MOV ISR, #1
        MOV R3, #8
abit:   WAIT C1 -> cond if SCL
        WAIT SCL, SHI SDA
        DEC R3
        KICK -> abit if !Z
        WAIT C1 -> cond if SCL
        MATCH R0, #0xFE
        SEEK #0 -> idle if !Z           ; drop unused host words
        SCL.oe=1, KICK
        WAIT !RXF, PUSH, T=R1 -> raddr if I
        CLR R4                          ; R4 = 0: the command comes first
        CLR R5
ack:    T=R1
        WAIT TICK, SDA.oe=1
        WAIT TICK, SCL.oe=0
        WAIT SCL, KICK
        WAIT C1 -> cond if SCL
        T=R1, KICK
        WAIT TICK, SDA.oe=0
        MOV ISR, #2
        MOV R3, #8
wbit:   WAIT SCL -> one if SDA           ; a bit counts only once SCL is low again: the
        WAIT C1 -> condw if SCL         ; clock of a STOP or repeated START must not
        SHI SCL -> wb1                  ; reach the PEC
one:    WAIT C1 -> condw if SCL
        SHI SCLN
wb1:    DEC R3
        KICK -> wbit if !Z
        SCL.oe=1, ADD R4, #0            ; stretch while deciding
        MOV R2, R4 -> data if !Z

        WAIT !RXF, PUSH                 ; the command
        WAIT !TXE, PULL
        MOV R5, OSR
        AND R5, #0x0F
        MOV R4, OSR
        AND R4, #0xF0
        MOV R2, R4
        AND R2, #0x40
        -> ack if Z
        -> park

data:   AND R2, #0x10
        ADD R5, #0 -> blk if !Z
        -> extra if Z
        DEC R5
        WAIT !RXF, PUSH -> ack
blk:    XOR R4, #0x10
        MOV R5, ISR
        AND R5, #0xFF
        WAIT !RXF, PUSH -> ack
extra:  MOV R2, R4                      ; the PEC, or a byte too many
        AND R2, #0x20
        -> over if Z
        XOR R4, #0x20
        -> ack if CRCM
        XOR R4, #0x01 -> park
over:   MOV R2, R4                      ; set bit 1 once
        AND R2, #0x02
        -> park if !Z
        XOR R4, #0x02
park:   SDA.oe=0, SCL.oe=0, KICK -> park if !C0 ; NACK: wait for START or STOP

        -> cond
condw:  XOR R3, #8                      ; a STOP belongs into the first bit of a byte
        -> cond if Z
        MOV R5, #1                      ; else the byte was cut short: too few
cond:   SDA.oe=0, SCL.oe=0, KICK -> start if !SDA
end:    MOV ISR, R4
        AND ISR, #0x7F
        ADD R5, #0
        -> end1 if Z
        XOR ISR, #0x04
end1:   KICK -> end1 if RXF
        PUSH -> idle0

raddr:  WAIT TICK, SDA.oe=1             ; ACK, then send
        WAIT TICK, SCL.oe=0
        WAIT SCL, KICK
        WAIT C1 -> cond if SCL
rword:  SCL.oe=1, KICK
        WAIT !TXE, PULL, T=R1
        MOV R2, OSR
        MOV R3, OSR
        AND R3, #0x20
        MOV R3, #8 -> tpec if !Z
tbit:   WAIT TICK, SDA.oe=~S, SHO
        WAIT TICK, SCL.oe=0
        WAIT SCL, KICK
        WAIT C1, DEC R3 -> cond if SCL
        T=R1, KICK
        -> tbit if !Z
mack:   WAIT TICK, SDA.oe=0
        WAIT TICK, SCL.oe=0
        WAIT SCL, KICK -> park if SDA   ; NACK: the controller has enough
        WAIT C1, MOV R3, R2 -> cond if SCL
        AND R3, #0x08
        -> rword if Z
        -> park                         ; nothing left: it reads ones
tpec:   WAIT TICK, SDA.oe=~A, ACC shift
        WAIT TICK, SCL.oe=0
        WAIT SCL, KICK
        WAIT C1, DEC R3 -> cond if SCL
        T=R1, KICK
        -> tpec if !Z
        -> mack

late:   SDA.oe=0, SCL.oe=0, KICK
        MOV R4, #0x08
        CLR R5 -> end
