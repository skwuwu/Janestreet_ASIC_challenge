; I3C controller, SDR: dynamic address assignment, CCCs, private writes and reads,
; in-band interrupts and hot-join. The only controller of a pure I3C bus.
;
; SDA uio0, SCL uio1, both with a pull-up. Open drain for address headers, ACKs and the
; ENTDAA arbitration, push-pull for data. SCL is always driven, so there is no clock
; stretching: the controller pauses with SCL low when the host is slow.
; Host words, one operation each:
;   {byte, 0x01}  START or repeated START, then the address header (address and R/W)
;   {byte, 0x02}  write a byte with its parity bit
;   n << 3 | 3    read until the target ends the message, at most n (1-8191) bytes
;   {a, 0x04}     one round of ENTDAA: read PID, BCR and DCR (8 bytes), then assign
;                 a = {address[6:0], odd parity}; after a header that was ACKed
;   0x0000        STOP
; RX words: 0x00dd is a data byte, 0xFFxx an event:
;   0xFFFF ACK        after a header or an assigned address
;   0xFFFE NACK       the rest of the transaction, up to its STOP word, is dropped
;   0xFFFD interrupt  next word: address and R/W bit of the target, then any payload
;   0xFFFC the target ended the read      0xFFFB the controller ended it after n bytes
;   0xFFFA STOP done, bus free            0xFFF9 SDA stuck low, waiting for a host word
; Interrupts come while the bus is free or in place of a header after START; that header
; is then sent again by itself. The engine ACKs interrupts (R/W = 1) and hot-join (0x04)
; and NACKs a request to take over the bus. Whether a payload follows is fixed by the
; address: the host gives odd addresses to targets with BCR[2] set, even ones to others.
; If the host stalls inside a transaction for 20 ms the watchdog releases the bus.
; R0 = push-pull half period - 1, R1 = open-drain low time - 1 (at least 200 ns).
.set HALF 6
.set ODLOW 15
.set TIMEOUT 600000                     ; 10 ms; the watchdog acts after two of them
.set IBIMAX 16                          ; longest interrupt payload, up to 31
.pin SDA 0 uio0
.pin SCL 1 uio1
.shift out=msb obits=16 fill=1 in=msb ibits=8
.crc width=1 poly=1 residue=0 src=out
.buffer tx rx
.timeout TIMEOUT watchdog
.lut C0 S SDA 0b0100                    ; we send 1, the bus is 0
.lut C1 SDA Z 0b1000                    ; the target has more, we have enough
.lut C2 SDA Z 0b0001                    ; still low, and clocks left
.reg R0 HALF-1
.reg R1 ODLOW-1

        SCL.out=1, SCL.oe=1, ACC on
idle:   KICK -> ibi if !SDA
        -> idle if TXE
        PULL
        MOV R2, OSR
        MOV R3, R2
        AND R3, #7
        DEC R3
        -> idle if !Z                   ; only a header starts a transaction
        SDA.out=0, SDA.oe=1, T=R0
        WAIT TICK, SCL.out=0 -> hd
ibi:    CLR R2, SDA.out=0, T=R0         ; a target pulls SDA low: give it clocks
        MOV R5, #1
        WAIT TICK, SCL.out=0, CLR OSR -> hb

; ------------------------------------------------------------- address header
hd:     MOV OSR, R2
        CLR R5
hb:     SDA.oe=~S, T=R1
        WAIT TICK, SCL.out=1, T=R0
        WAIT TICK, SCL.out=0, SHX SDA -> lost if C0
hn:     -> hb if !ISRF
        XOR R5, #0
        -> won if !Z
        CLR ISR, SDA.oe=0, T=R1
        WAIT TICK, SCL.out=1, T=R0
        WAIT TICK, SCL.out=0 -> nack if SDA
        ADD ISR, #-1
        WAIT !RXF, PUSH -> next
lost:   CLR OSR                         ; release SDA, listen to the rest
        MOV R5, #1 -> hn

nack:   ADD ISR, #-2
        WAIT !RXF, PUSH
drop:   WAIT !TXE, PULL
        MOV R3, OSR
        AND R3, #7
        -> drop if !Z
        -> stop

; ------------------------------------------------------------- next operation, SCL low
next:   WAIT !TXE, PULL
        KICK
        MOV R2, OSR
        MOV R3, R2
        AND R3, #7
        DEC R3 -> stop if Z
        DEC R3 -> sr if Z
        DEC R3 -> wr if Z
        MOV R4, R2 -> rop if Z

        MOV R4, #8                      ; ENTDAA: 64 bits, lowest wins
db:     T=R1
        WAIT TICK, SCL.out=1, T=R0
        WAIT TICK, SCL.out=0, SHI SDA -> db if !ISRL
        WAIT !RXF, PUSH
        DEC R4
        -> db if !Z
        -> hd                           ; the address goes out like a header

sr:     SDA.oe=0, T=R1                  ; repeated START
        WAIT TICK, SCL.out=1, T=R0
        WAIT TICK, SDA.out=0
        SDA.oe=1
        WAIT TICK, SCL.out=0 -> hd

; ------------------------------------------------------------- write
wr:     ACC clr
wb:     SDA.out=S, SDA.oe=1, T=R0
        WAIT TICK, SCL.out=1
        WAIT TICK, SCL.out=0, SHX SDA -> wb if !ISRL
        SDA.out=~A, CLR ISR, T=R0       ; odd parity
        WAIT TICK, SCL.out=1
        WAIT TICK, SCL.out=0 -> next

; ------------------------------------------------------------- read
rop:    XOR R4, #3                      ; 8 n
rb:     T=R0
        WAIT TICK, SCL.out=1
        WAIT TICK, SCL.out=0, SHI SDA -> rb if !ISRL
        WAIT !RXF, PUSH
        KICK, T=R0
        WAIT TICK, SCL.out=1, ADD R4, #-8
        WAIT TICK -> enough if C1
        SCL.out=0 -> rb if SDA
        ADD ISR, #-4
        WAIT !RXF, PUSH
        XOR R5, #0
        -> next if Z
aft:    XOR R2, #0                      ; after an interrupt: STOP, or our header again
        -> sr if !Z
        -> stop
enough: SDA.out=0, SDA.oe=1, T=R0       ; repeated START in place of the next byte
        WAIT TICK, SCL.out=0, ADD ISR, #-5
        WAIT !RXF, PUSH
        XOR R5, #0
        -> own if Z
        XOR R2, #0
        -> hd if !Z
        -> stop
own:    WAIT !TXE, PULL
        KICK
        MOV R2, OSR
        MOV R3, R2
        AND R3, #7
        -> hd if !Z
        -> stop

; ------------------------------------------------------------- interrupt
won:    MOV R4, ISR -> ack if I
        XOR R4, #4                      ; hot-join
        MOV R4, ISR -> ack if Z
        SDA.oe=0 -> w9
ack:    SDA.oe=1
w9:     CLR ISR, T=R1
        WAIT TICK, SCL.out=1, T=R0
        WAIT TICK, SCL.out=0, ADD ISR, #-3
        WAIT !RXF, PUSH, SDA.oe=0
        MOV ISR, R4
        WAIT !RXF, PUSH
        AND R4, #3
        XOR R4, #3
        -> aft if !Z
        MOV R4, #IBIMAX*8 -> rb

; ------------------------------------------------------------- STOP
stop:   SDA.out=0, SDA.oe=1, T=R0
        WAIT TICK, SCL.out=1
st1:    WAIT TICK, SDA.oe=0, T=R1
        WAIT TICK
        ADD ISR, #-6 -> free if SDA
        MOV R4, #9                      ; a target holds SDA: clock it free
sk:     WAIT TICK, SCL.out=0
        WAIT TICK, SCL.out=1, DEC R4
        WAIT TICK -> sk if C2
        -> fix if SDA
        SCL.out=0, ADD ISR, #-1
        WAIT !RXF, PUSH
held:   KICK -> held if TXE
        PULL -> stop
fix:    SDA.oe=1, CLR ISR, T=R0 -> st1  ; high for now: START and STOP at once
free:   WAIT !RXF, PUSH -> idle
