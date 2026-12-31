; LIN responder (slave task) through a LIN transceiver: TX on uo0, RX on ui0.
; It measures the bit time on every sync byte and answers without the host.
; The host fills the TX ring once, before the first frame:
;   words 0-63, one per identifier: {position[15:8], PID[7:0]}. PID 0 = ignore the
;     identifier. position 0 = receive the response, else the ring word where our
;     response starts.
;   responses: {last[8], byte[7:0]}, checksum included. The host may rewrite the
;     ring rows with the buffer write command to update them.
; RX words: 0xFF00 | PID for every listed identifier, then for received responses
;   {stop[8], byte[7:0]} per byte and 0xFFFF at the end.
; A header whose PID parity is wrong is ignored. Bit error: the node releases the
; bus, sets F0 and waits for the next break.
.set BIT 3000                           ; nominal, to tell a break from data
.set TOUT 60000
.pin TX 0 uo0 oinv
.pin RX 1 ui0
.pin TXL 2 uo0 in
.shift out=lsb obits=16 in=lsb ibits=16
.buffer tx rx
.lut C0 RX TXL 6
.lut C1 TICK RX 13                      ; TICK or bus dominant
.lut C2 TICK RX 14                      ; TICK or bus recessive
.reg R1 TOUT-1
.reg R2 BIT*21//2                        ; more than 10 dominant bits: a break

idle:   WAIT RX, TX.out=0
        WAIT !RX, T=R2
        WAIT C2 -> idle if RX           ; recessive too early: not a break
        WAIT RX, MOV R3, #4             ; delimiter
        WAIT !RX, T=R1                  ; sync byte: start bit
sync:   WAIT RX
        WAIT fall(RX), DEC R3
        -> sync if !Z
        T=cap                           ; eight bit times
        MOV OSR, R5
        SHO
        SHO
        SHO
        SHO
        MOV R0, OSR                     ; half a bit
        DEC R0
        WAIT RX                         ; stop bit
        WAIT !RX, T=R0, MOV R3, #9      ; PID
        CLR ISR
        WAIT TICK -> idle if RX
pbit:   WAIT TICK
        WAIT TICK, SHI RX
        DEC R3
        -> pbit if !Z
        MOV R3, #7
align:  SHI TXL                         ; seven 1s: the PID moves to bits 7:0, stop to 8
        DEC R3
        -> align if !Z
        MOV R4, ISR
        AND R4, #0x3F
        SEEK R4                         ; look the identifier up
        WAIT !TXE, PULL
        MOV R4, OSR
        MATCH R4, #0xFF
        -> idle if !Z                   ; not ours, or bad parity
        PUSH
        MOV R3, #8
hi:     SHO
        DEC R3
        -> hi if !Z
        MOV R4, OSR
        XOR R4, #0
        -> rcv if Z
        SEEK R4
byte:   WAIT !TXE, PULL
        WAIT TICK
        WAIT TICK, TX.out=1, MOV R3, #8
        WAIT TICK -> berr if C0
bit:    WAIT TICK, TX.out=~S, SHO
        WAIT TICK, DEC R3 -> berr if C0
        -> bit if !Z
        WAIT TICK, TX.out=0
        WAIT TICK -> berr if C0
        -> byte if !S
        -> idle
berr:   TX.out=0, FLAG set 0 -> idle

rcv:    T=R1, CLR ISR
        WAIT C1 -> end if RX
        T=R0, MOV R3, #9
        WAIT TICK -> rcv if RX
rbit:   WAIT TICK
        WAIT TICK, SHI RX
        DEC R3
        -> rbit if !Z
        PUSH -> rcv
end:    SHI TXL -> end if !ISRL
        PUSH -> idle
