; CAN 2.0A node (standard 11-bit identifiers) on one engine: transmit with
; arbitration, receive with acknowledge. TX on uo0 and RX on ui0 through a CAN
; transceiver (dominant = 0).
;
; Firmware handles SOF, bit stuffing (run-length, equal mode, 5), CRC15,
; arbitration, bit errors, CRC delimiter, ACK slot, EOF and intermission.
; Error frames, overload frames, error counters and extended frames are not
; implemented.
;
; Host TX words: header = number of field bits after RTR (IDE, r0, DLC, data),
;   then ID[10:0], RTR, IDE, r0, DLC[3:0], data, MSB first in 16-bit words.
; Host RX words, in order:
;   {ID[10:0], RTR}, {IDE, r0, DLC[3:0]}, one word per data byte,
;   then status 0x8020 | crc_ok (we acknowledged when crc_ok = 1).
; TX status words: 0x8001 sent and acknowledged, 0x8003 no ACK,
;   0x8002 lost arbitration, 0x8004 bit error.
; After 0x8002 or 0x8004 the engine releases the bus and parks. The host pops
; the status word, restarts the engine (run + restart, which clears both FIFOs)
; and pushes again from the failed frame on. The restarted node waits for bus
; idle as at power-up. A node that loses arbitration does not receive the
; winning frame.
;
; Timing: R0 = cycles per bit - 1. Receiving, the timer ticks at bit centers
; and resynchronizes on every recessive-to-dominant edge. Transmitting, every
; tick reloads half a bit, so ticks alternate between bit boundaries (drive)
; and bit centers (sample); the node's own edges shift the sample point by the
; transceiver loop delay. C0 is true when the bus differs from what this node
; drives (own TX read back through the on-chip loopback).
;
; TX has output inversion, so out = 1 is dominant and the pad is recessive
; after reset or restart, before the first row runs.
.set BIT 40
.pin TX 0 uo0 oinv
.pin RX 1 ui0
.pin TXL 2 uo0 in
.shift out=msb obits=16 in=msb ibits=16
.crc width=15 poly=0x4599 residue=0 src=in
.rl src=in mode=equal len=5
.resync fall(RX)
.lut C0 RX TXL 6
.lut C1 TICK RX 13                       ; TICK or bus dominant
.reg R0 BIT-1
.reg R1 0x8000

        T=R0
        MOV R4, #11 -> wi                   ; wait for bus idle before anything
idle:   -> rx if !RX                        ; SOF from another node
        -> idle if TXE
        -> tx

; ---------------------------------------------------------------- bus idle
wrst:   MOV R4, #11
wi:     WAIT TICK, CLR ISR -> wrst if !RX   ; count recessive bits at bit centers
        SHI RX                              ; keeps run-length last bit = recessive
        DEC R4
        -> wi if !Z
        -> idle

; ---------------------------------------------------------------- receive
rx:     ACC clr
        ACC on
        WAIT TICK, CLR ISR                  ; SOF center (resync centred the timer)
        SHI RX                              ; SOF into CRC and run-length
        CLR ISR
        MOV R4, #12
rid:    WAIT TICK -> ridst if RUN           ; ID and RTR
        SHI RX
        DEC R4
        -> rid if !Z
        MOV R2, ISR
        PUSH
        MOV R4, #6
rct:    WAIT TICK -> rctst if RUN           ; IDE, r0, DLC
        SHI RX
        DEC R4
        -> rct if !Z
        MOV R3, ISR
        PUSH
        AND R2, #1
        -> rcrc if !Z                       ; remote frame: no data
        MOV R4, R3
        AND R4, #8
        -> rd8 if !Z                        ; DLC 8-15: 8 bytes
        AND R3, #7
        -> rcrc if Z                        ; DLC 0
        -> rbyte
rd8:    MOV R3, #8
rbyte:  MOV R4, #8
rdb:    WAIT TICK -> rdbst if RUN
        SHI RX
        DEC R4
        -> rdb if !Z
        PUSH
        DEC R3
        -> rbyte if !Z
rcrc:   MOV R4, #15
rc:     WAIT TICK -> rcst if RUN
        SHI RX
        DEC R4
        -> rc if !Z
        WAIT TICK -> rdel if !RUN           ; stuff bit after the CRC, or the delimiter
        STUFF
        WAIT TICK                           ; delimiter center
rdel:   T=half, MOV ISR, R1                 ; next tick: ACK slot boundary
        XOR ISR, #0x20
        -> rnak if !CRCM
        XOR ISR, #1
        WAIT TICK, TX.out=1, T=half         ; ACK slot: acknowledge
        WAIT TICK, T=half
        WAIT TICK, TX.out=0, T=half         ; ACK delimiter boundary
        WAIT TICK, PUSH                     ; ACK delimiter center
        MOV R4, #10 -> wi                   ; EOF and intermission
rnak:   PUSH
        WAIT TICK, T=half                   ; ACK slot boundary; next tick at its center
        MOV R4, #12 -> wi                   ; ACK slot, delimiter, EOF, intermission
ridst:  STUFF -> rid
rctst:  STUFF -> rct
rdbst:  STUFF -> rdb
rcst:   STUFF -> rc

; ---------------------------------------------------------------- transmit
tx:     PULL
        MOV R2, OSR                         ; field bits after RTR
        CLR OSR
        ACC clr
        T=half, ACC on                      ; next tick: a bit boundary
        WAIT C1 -> txj if !RX               ; another node's SOF first: join it
        TX.out=1, T=half -> sofc            ; SOF on our boundary
txj:    TX.out=1                            ; same SOF bit: arbitration decides
sofc:   WAIT TICK, T=half, SHI RX           ; SOF center
        MOV R4, #12
arb:    WAIT TICK, T=half, CLR ISR -> arbst if RUN  ; boundary: ID and RTR
        -> arbx if !OSRE
        PULL
arbx:   TX.out=~S, SHO
        WAIT TICK, T=half, SHI RX -> lost if C0     ; center: recessive overwritten
        DEC R4
        -> arb if !Z
        MOV R4, R2
dat:    WAIT TICK, T=half, CLR ISR -> datst if RUN  ; IDE, r0, DLC, data
        -> datx if !OSRE
        PULL
datx:   TX.out=~S, SHO
        WAIT TICK, T=half, SHI RX -> berr if C0
        DEC R4
        -> dat if !Z
        ACC off
        MOV R4, #15
crc:    WAIT TICK, T=half, CLR ISR -> crcst if RUN  ; CRC sequence
        TX.out=~A, ACC shift
        WAIT TICK, T=half, SHI RX -> berr if C0
        DEC R4
        -> crc if !Z
        WAIT TICK, T=half -> tdel if !RUN   ; boundary: stuff bit due after the CRC?
        TX.out=~, STUFF
        WAIT TICK, T=half -> berr if C0
        WAIT TICK, T=half
tdel:   TX.out=0, CLR OSR
        WAIT TICK, T=half                   ; CRC delimiter center
        WAIT TICK, T=half                   ; ACK slot boundary
        WAIT TICK, MOV ISR, R1 -> nak if RX ; ACK slot center; full-bit ticks again
        XOR ISR, #1 -> tend
nak:    XOR ISR, #3
tend:   PUSH
        MOV R4, #11 -> wi
arbst:  TX.out=~, STUFF
        WAIT TICK, T=half -> lost if C0
        -> arb
datst:  TX.out=~, STUFF
        WAIT TICK, T=half -> berr if C0
        -> dat
crcst:  TX.out=~, STUFF
        WAIT TICK, T=half -> berr if C0
        -> crc
lost:   TX.out=0, MOV ISR, R1               ; release the bus
        XOR ISR, #2 -> fail
berr:   TX.out=0, MOV ISR, R1
        XOR ISR, #4
fail:   PUSH
        WAIT FALSE                          ; park until the host restarts the engine
