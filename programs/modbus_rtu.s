; Modbus RTU link layer, 8E1, through an RS-485 transceiver: TX on uo0, RX on ui0,
; driver enable on uo1. The engine finds frame boundaries (3.5 characters of
; silence), checks and generates parity and CRC16, and turns the driver around.
; Host TX words: {last[8], byte[7:0]}, address byte first, without the CRC. Frames
;   are sent only on a silent bus. Push whole frames: a gap inside one breaks it.
; RX words: {stop[9], parity[8], byte[7:0]} per character, CRC included, then
;   0xFFFF for a good frame or 0xFFFE when a stop bit, a parity bit or the CRC is
;   wrong.
.set BIT 3125                           ; 19200 bit/s
.set SILENCE 77                         ; half bits in 3.5 characters of 11 bits
.pin TX 0 uo0
.pin RX 1 ui0
.pin DE 2 uo1
.pin ONE 3 uo0 in                       ; our own idle line, for the status words
.pin ZERO 4 uo0 in inv
.shift out=lsb obits=9 in=lsb ibits=16
.crc width=16 poly=0x8005 residue=0 src=both
.buffer tx rx
.lut C1 TICK RX 13                      ; TICK or start bit
.reg R0 BIT//2-1

        TX.out=1, DE.out=0, T=R0
quiet:  MOV R3, #SILENCE
qw:     WAIT C1 -> quiet if !RX
        DEC R3
        -> qw if !Z
idle:   -> rx if !RX
        -> idle if TXE
        -> tx

; ---------------------------------------------------------------- receive
rx:     ACC set
        CLR R5                          ; no error yet
char:   T=R0, CLR ISR                   ; next tick: center of the start bit
        CLR R2
        MOV R1, #8
        WAIT TICK -> gap0 if RX         ; glitch
bit:    WAIT TICK, ACC on
        WAIT TICK, SHI RX -> b0 if !RX
        XOR R2, #1
b0:     DEC R1
        -> bit if !Z
        WAIT TICK, ACC off
        WAIT TICK, SHI RX -> p0 if !RX
        XOR R2, #1
p0:     WAIT TICK
        WAIT TICK, SHI RX -> s1 if RX
        MOV R5, #1
s1:     XOR R2, #0
        -> par if Z
        MOV R5, #1
par:    PUSH
gap0:   MOV R3, #SILENCE
gap:    WAIT C1 -> char if !RX
        DEC R3
        -> gap if !Z
        XOR R5, #0
        -> bad if !Z
        -> good if CRCM
bad:    SHI ZERO
good:   SHI ONE -> good if !ISRL
        PUSH -> idle

; ---------------------------------------------------------------- transmit
tx:     DE.out=1, T=R0, ACC set
        ACC on
tw:     WAIT !TXE, PULL
        CLR R2
        MOV R1, #8
        WAIT TICK
        WAIT TICK, TX.out=0
tb:     WAIT TICK
        WAIT TICK, TX.out=S, SHO -> t0 if !S
        XOR R2, #1
t0:     DEC R1
        -> tb if !Z
        WAIT TICK, XOR R2, #0
        -> tp0 if Z
        WAIT TICK, TX.out=1 -> tst
tp0:    WAIT TICK, TX.out=0
tst:    WAIT TICK
        WAIT TICK, TX.out=1
        -> tw if !S                     ; bit 8, now first in the OSR
        ACC off
        MOV R4, #2
tc:     CLR R2
        MOV R1, #8
        WAIT TICK
        WAIT TICK, TX.out=0
tcb:    WAIT TICK
        WAIT TICK, TX.out=A, ACC shift -> tc0 if !ACC
        XOR R2, #1
tc0:    DEC R1
        -> tcb if !Z
        WAIT TICK, XOR R2, #0
        -> tcp0 if Z
        WAIT TICK, TX.out=1 -> tcst
tcp0:   WAIT TICK, TX.out=0
tcst:   WAIT TICK
        WAIT TICK, TX.out=1
        DEC R4
        -> tc if !Z
        WAIT TICK
        WAIT TICK, DE.out=0 -> quiet    ; a full stop bit, then release the bus
