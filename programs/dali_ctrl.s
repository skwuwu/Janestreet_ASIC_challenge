; DALI application controller (IEC 62386): forward frames of 16 or 24 bits, send-twice,
; backward frames, and frames other devices send by themselves.
;
; TX uo0 (high = bus released), RX ui0 (the bus level), through a DALI transceiver.
; Host words: {reply[7], twice[6], bits[5:0]}, bits = 16 or 24, then the frame, MSB
;   first and left-aligned, in one or two words.
; RX words: 0x00dd for each received byte; events:
;   0xFF80 + n  a frame of n bits was received (the bytes before), also unasked
;   0xFFFF  no reply          0xFFFE  bad frame; as a reply: several devices said yes
;   0xFFFD  the bus did not follow (collision, no power) or is low for 50 ms
;   0xFFFC  sent, no reply asked for
; TE is half a bit. Before each frame the bus is quiet for SETTLE half bits (14 ms).
.set TE 25000                           ; 1200 bit/s
.set SETTLE 34
.set REPLY 36                           ; 15 ms
.set TIMEOUT 3000000
.pin TX 0 uo0 oinv
.pin RX 1 ui0 filter=8
.pin TXL 2 uo0 in
.shift out=msb obits=16 in=msb ibits=8
.buffer tx rx
.timeout TIMEOUT
.lut C0 TICK RX 0b1101                  ; TICK or bus low
.lut C1 TXL RX 0b0110                   ; the bus is not what we drive
.lut C2 TICK RX 0b1110                  ; TICK or bus high
.reg R0 TE-1
.reg R1 TE+TE//2-1

        KICK                            ; the input starts low after a reset
low:    -> calm if RX
        -> low if !TMO
        -> fault
calm:   MOV R3, #4, T=R0                ; ignore what is left of a broken frame
c1:     WAIT C0 -> low if !RX
        DEC R3
        -> c1 if !Z
quiet:  MOV R3, #SETTLE, T=R0
q1:     WAIT C0 -> frame if !RX
        DEC R3
        -> q1 if !Z
idle:   -> frame if !RX
        -> idle if TXE
        PULL
        MOV R2, OSR
        WAIT !TXE, PULL
        MOV R4, OSR
        MOV R3, R2
        AND R3, #8
        -> send if Z
        WAIT !TXE, PULL
        MOV R5, OSR

; ------------------------------------------------------------- forward frame
send:   MOV OSR, R4
        MOV R3, R2
        AND R3, #0x3F
        TX.out=1, T=R0                  ; start bit: low, then high
        WAIT TICK, TX.out=0 -> fault if C1
bit:    WAIT TICK, TX.out=S -> fault if C1
        WAIT TICK, TX.out=~S, SHO -> fault if C1
        DEC R3 -> b1 if !OSRE
        MOV OSR, R5
b1:     -> bit if !Z
        WAIT TICK, TX.out=0 -> fault if C1
        WAIT TICK -> fault if C1        ; our own last edge is through the filter
        MOV R3, R2
        AND R3, #0x40
        -> once if Z
        XOR R2, #0x40
        MOV R3, #SETTLE
tw:     WAIT C0 -> fault if !RX
        DEC R3
        -> tw if !Z
        -> send
once:   MOV R3, R2
        AND R3, #0x80
        MOV R3, #REPLY -> rep if !Z
        ADD ISR, #-4
        WAIT !RXF, PUSH -> quiet
rep:    WAIT C0 -> frame if !RX
        DEC R3
        -> rep if !Z
        ADD ISR, #-1
        WAIT !RXF, PUSH -> quiet
fault:  TX.out=0, ADD ISR, #-3
        WAIT !RXF, PUSH
        WAIT RX, KICK -> low

; ------------------------------------------------------------- a frame on the bus
frame:  CLR R3, T=R1
        WAIT C2 -> bad if !RX           ; middle of the start bit
half:   T=R1
        WAIT TICK, T=R0 -> one if !RX   ; in the first half of the next bit
        WAIT C0 -> end if RX            ; stays high: stop
        SHI RX -> got
one:    WAIT C2 -> bad if !RX
        SHI RX
got:    ADD R3, #1
        -> half if !ISRF
        WAIT !RXF, PUSH -> half
end:    MOV R4, R3
        AND R4, #7
        -> bad if !Z
        ADD R3, #0
        -> bad if Z
        MOV ISR, R3
        ADD ISR, #-128
        WAIT !RXF, PUSH -> quiet
bad:    CLR ISR
        ADD ISR, #-2
        WAIT !RXF, PUSH
        KICK -> low
