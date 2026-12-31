; SMBus controller. The engine runs whole transactions: START, bytes, PEC (CRC-8),
; block length, STOP, and what to do when something goes wrong.
; SDA uio0, SCL uio1, open-drain.
; One host word per byte: {data[15:8], flags[7:0]}. Flags:
;   0x80 START     (repeated) START first; the data is then address and R/W
;   0x40 READ      receive a byte; data is ignored
;   0x20 PEC       write: send the PEC; read: receive it and check it
;   0x10 COUNT     with READ: this byte is a block length, that many bytes follow
;   0x08 STOP      last word of the transaction; a read ends with NACK
;   0x04 BUSRESET  alone with STOP: hold SCL low for two timeouts
; RX words: 0x100 | byte for every received byte (not the PEC), then the result:
;   0 done, 1 NACK, 2 bad PEC, 3 arbitration lost, 4 timeout, bus cleared,
;   5 timeout, SCL or SDA still low. After 1-5 follows the host word it stopped at,
;   and the rest of the transaction, up to its STOP word, is dropped.
; A timeout is SCL low (stretching, or a slow host) or the bus busy for TIMEOUT. The
; engine then releases both lines, clocks SCL until SDA is free (at most nine times)
; and sends a STOP. The watchdog frees the bus if this program itself hangs.
; R0 = half of tLOW - 1, R1 = tHIGH - 1, R2 = bus free time / 2 (defaults: 100 kHz).
.set T_LOW_HALF 149
.set T_HIGH 297
.set T_FREE 3000                        ; 50 us: no controller holds SCL high for longer
.set TIMEOUT 26 * 60000                 ; 26 ms; SMBus: 25 to 35 ms
.pin SDA 0 uio0 filter=4
.pin SCL 1 uio1 filter=4
.shift out=msb obits=16 fill=1 in=msb ibits=16
.crc width=8 poly=0x07 residue=0 src=both
.buffer tx rx
.timeout TIMEOUT watchdog
.trap TMO -> abort
.lut C0 S SDA 0b0100                    ; we send 1, the bus is 0
.lut C1 TICK SCL 0b1101                 ; end of our high time, or of someone else's
.lut C2 ACC SDA 0b0100                  ; as C0 for the PEC
.lut C3 SDA SCL 0b1000                  ; both lines high
.reg R0 T_LOW_HALF
.reg R1 T_HIGH
.reg R2 T_FREE // 2

        SDA.out=0, SCL.out=0, ACC on
idle:   SDA.oe=0, SCL.oe=0, KICK -> idle if TXE
        PULL
        MOV R4, OSR
        MOV R3, R4
        AND R3, #0x04
        ACC clr -> reset if !Z
        TRAP on
free:   MOV R3, R2                      ; both lines high for all of T_FREE
fr1:    DEC R3 -> free if !C3
        -> fr1 if !Z
        -> sta

next:   MOV R3, R4                      ; the byte is done, SCL is low
        AND R3, #0x08
        -> fin if !Z
        WAIT !TXE, PULL
        MOV R4, OSR
        MOV R3, R4
        AND R3, #0x80
        -> disp if Z
        WAIT TICK, SDA.oe=0             ; repeated START
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1
        WAIT C1 -> lost if !C3
sta:    SDA.oe=1, T=R1
        WAIT C1, SCL.oe=1, T=R0
        KICK
disp:   MOV R3, R4
        AND R3, #0x40
        MOV R3, R4 -> read if !Z
        AND R3, #0x20
        MOV R3, #8 -> wpec if !Z

wbit:   WAIT TICK, SDA.oe=~S            ; mid-low
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1 -> lost if C0
        WAIT C1, SCL.oe=1, T=R0, SHO
        KICK
        DEC R3
        -> wbit if !Z
wack:   WAIT TICK, SDA.oe=0
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1 -> nack if SDA
        WAIT C1, SCL.oe=1, T=R0
        KICK -> next
wpec:   WAIT TICK, SDA.oe=~A
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1 -> lost if C2
        WAIT C1, SCL.oe=1, T=R0, ACC shift
        KICK
        DEC R3
        -> wpec if !Z
        -> wack
nack:   WAIT C1, SCL.oe=1, T=R0, MOV R5, #1 -> stop

read:   MOV ISR, #1
        MOV R3, #8
rbit:   WAIT TICK, SDA.oe=0
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1, SHI SDA
        WAIT C1, SCL.oe=1, T=R0
        KICK
        DEC R3
        -> rbit if !Z
        MOV R3, R4
        AND R3, #0x20
        MOV R3, R4 -> rnak if !Z        ; the PEC: no word, always NACK
        AND R3, #0x10
        ADD R5, #0 -> rcnt if !Z
        -> rpush if Z                   ; Z from here on: no block byte left
        DEC R5 -> rpush
rcnt:   XOR R4, #0x10
        MOV R5, ISR
        AND R5, #0xFF
rpush:  WAIT !RXF, PUSH -> rack if !Z
        MOV R3, R4
        AND R3, #0x08
        -> rnak if !Z
rack:   WAIT TICK, SDA.oe=1 -> rclk
rnak:   WAIT TICK, SDA.oe=0
rclk:   WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1
        WAIT C1, SCL.oe=1, T=R0
        KICK
        ADD R5, #0
        -> read if !Z
        -> next

fin:    MOV R3, R4                      ; R5 = 0
        AND R3, #0x20
        -> stop if Z
        -> stop if CRCM                 ; true after a PEC we sent, too
        MOV R5, #2
stop:   WAIT TICK, SDA.oe=1
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1
        WAIT C1, SDA.oe=0
rep:    TRAP off
rep1:   KICK -> rep1 if RXF
        MOV ISR, R5
        PUSH
        ADD R5, #0
        MOV ISR, R4 -> flush if Z
rep2:   KICK -> rep2 if RXF
        PUSH
flush:  MOV R3, R4
        AND R3, #0x08
        MOV R5, #0 -> idle if !Z
fl1:    KICK -> fl1 if TXE
        PULL
        MOV R4, OSR -> flush

lost:   SDA.oe=0, SCL.oe=0, MOV R5, #3 -> rep

abort:  SDA.oe=0, SCL.oe=0, MOV R5, #4
        KICK
        MOV R3, #10, T=R1
        WAIT TICK, TRAP on -> stuck if !SCL
rec:    T=R0, SCL.oe=1, DEC R3 -> stop if SDA   ; SDA is free: STOP
        WAIT TICK -> stuck if Z
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1
        WAIT TICK -> rec
stuck:  SCL.oe=0, MOV R5, #5 -> rep

reset:  SCL.oe=1, KICK                  ; every target must let go after 35 ms
        WAIT TMO, KICK
        WAIT TMO, SCL.oe=0, MOV R5, #0 -> rep
