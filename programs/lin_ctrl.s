; LIN commander (master task), up to 20 kbit/s, through a LIN transceiver:
; TX on uo0, RX on ui0 (dominant = 0).
; Host words: {break[15], receive[8], byte[7:0]}. break = 1 sends the break and the
;   sync byte first, so the byte is a PID with its parity bits. receive = 1 releases
;   the bus after the byte and collects the response.
; RX words: {stop[8], byte[7:0]} per response byte; stop = 0 is a framing error.
;   0xFFFF ends a response, after TOUT cycles without a start bit. No byte before
;   it means that no node answered.
; Bit error: every bit sent is read back at its center. On a mismatch the node
;   releases the bus, sets F0, pushes 0xFFFF and stops until the host restarts it.
; The host computes the PID parity and the checksum.
.set BIT 3000
.set TOUT 60000                         ; 20 bits at 20 kbit/s
.pin TX 0 uo0 oinv                      ; out = 1 is dominant; recessive after reset
.pin RX 1 ui0
.pin TXL 2 uo0 in
.shift out=lsb obits=16 in=lsb ibits=16
.lut C0 RX TXL 6                        ; the bus is not what we drive
.lut C1 TICK RX 13                      ; TICK or bus dominant
.reg R0 BIT//2-1
.reg R1 TOUT-1
.reg R4 0x8000

        T=R0
idle:   WAIT !TXE, PULL
        MOV R2, OSR
        AND R2, R4
        -> byte if Z
        WAIT TICK, MOV R3, #26
        TX.out=1                        ; break: 13 dominant bits
brk:    WAIT TICK, DEC R3
        -> brk if !Z
        TX.out=0, MOV R3, #10           ; delimiter: one recessive bit
sync:   WAIT TICK
        WAIT TICK, TX.out=~, DEC R3     ; 0x55 with start and stop bit: ten alternating bits
        -> sync if !Z
byte:   WAIT TICK
        WAIT TICK, TX.out=1, MOV R3, #8 ; start bit
        WAIT TICK -> berr if C0
bit:    WAIT TICK, TX.out=~S, SHO
        WAIT TICK, DEC R3 -> berr if C0
        -> bit if !Z
        WAIT TICK, TX.out=0             ; stop bit
        WAIT TICK -> berr if C0
        -> idle if !S                   ; bit 8 is now first in the OSR
rcv:    T=R1, CLR ISR                   ; wait for a start bit
        WAIT C1 -> end if RX
        T=R0, MOV R3, #9
        WAIT TICK -> rcv if RX          ; glitch
rbit:   WAIT TICK
        WAIT TICK, SHI RX
        DEC R3
        -> rbit if !Z
        PUSH -> rcv
end:    T=R0
ones:   SHI RX -> ones if !ISRL
        PUSH -> idle
berr:   TX.out=0, FLAG set 0
        CLR ISR
        WAIT RX
bones:  SHI RX -> bones if !ISRL
        PUSH
        WAIT FALSE
