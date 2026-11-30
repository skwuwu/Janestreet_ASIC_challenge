; Arm Serial Wire Debug host (ADIv5 SW-DP), the chip drives SWCLK.
; SWDIO is push-pull with turnaround: oe drops for the target's ACK and read
; data and comes back after the turnaround cycle.
;
; Host words (LSB first):
;   request  {.., wparity, RnW, request[7:0]}  request[0] (Start) must be 1.
;            For a write, two more words follow: data[15:0], data[31:16].
;            The host computes both parity bits.
;   raw      word with bit 0 = 0, then one word clocked out as 16 raw bits
;            (line reset: four raw 0xFFFF words; JTAG-to-SWD 0xE79E; idle 0).
; RX words, read as one LSB-first bit stream:
;   read OK   3 words: ack[2:0], data[31:0], parity (36 bits)
;   otherwise 1 word: ack[2:0] (OK = 0b001; WAIT, FAULT and no answer end
;             the transfer after the turnaround)
;
; SWCLK changes on timer ticks; the host drives SWDIO on falling edges and
; samples just before rising edges. R0 = half period - 1.
.set HALF 2
.pin SWCLK 0 uo0
.pin SWDIO 1 uio0
.shift out=lsb obits=16 in=lsb ibits=16 autopush
.reg R0 HALF
.reg R1 0x2000          ; ACK OK (0b001) in ISR[15:13] after three LSB-first SHIs
.reg R2 0xE000          ; ACK mask

        SWCLK.out=0, SWDIO.oe=1, T=R0
cmd:    WAIT !TXE, PULL
        T=R0 -> raw if !S                   ; restart the half period after a stall
        MOV R4, #8
req:    WAIT TICK, SWCLK.out=0, SWDIO.out=S, SHO    ; falling: present request bit
        WAIT TICK, SWCLK.out=1, DEC R4              ; rising: target samples
        -> req if !Z
        MOV R3, OSR                         ; keep {wparity, RnW}
        WAIT TICK, SWCLK.out=0, SWDIO.oe=0  ; release for the turnaround
        WAIT TICK, SWCLK.out=1              ; turnaround edge; target drives ACK
        MOV R4, #3
ack:    WAIT TICK, SWCLK.out=0, DEC R4
        WAIT TICK, SWCLK.out=1, SHI SWDIO -> ack if !Z
        MATCH R1, R2
        MOV OSR, R3 -> ackbad if !Z
        -> read if S
write:  WAIT TICK, SWCLK.out=0
        WAIT TICK, SWCLK.out=1, PUSH        ; turnaround edge: target releases
        WAIT !TXE, PULL
        SWDIO.out=S, T=R0
        WAIT TICK, SWCLK.out=0, SWDIO.oe=1, SHO     ; data bit 0
wlo:    WAIT TICK, SWCLK.out=1 -> wdone if OSRE
        WAIT TICK, SWCLK.out=0, SWDIO.out=S, SHO -> wlo
wdone:  WAIT !TXE, PULL
        T=R0
whi:    WAIT TICK, SWCLK.out=0, SWDIO.out=S, SHO
        WAIT TICK, SWCLK.out=1 -> whi if !OSRE
        MOV OSR, R3
        SHO                                 ; drop RnW: S = write parity
        WAIT TICK, SWCLK.out=0, SWDIO.out=S
        WAIT TICK, SWCLK.out=1 -> cmd       ; target samples parity
read:   MOV R4, #33
rbit:   WAIT TICK, SWCLK.out=0, DEC R4
        WAIT TICK, SWCLK.out=1, SHI SWDIO -> rbit if !Z     ; data[31:0], parity
        SWDIO.out=0
        WAIT TICK, SWCLK.out=0
        WAIT TICK, SWCLK.out=1, PUSH        ; turnaround edge: target releases
        WAIT TICK, SWCLK.out=0, SWDIO.oe=1 -> cmd
ackbad: PUSH
        SWDIO.out=0
        WAIT TICK, SWCLK.out=0
        WAIT TICK, SWCLK.out=1              ; turnaround edge
        WAIT TICK, SWCLK.out=0, SWDIO.oe=1 -> cmd
raw:    WAIT !TXE, PULL
        T=R0
rawb:   WAIT TICK, SWCLK.out=0, SWDIO.out=S, SHO
        WAIT TICK, SWCLK.out=1 -> rawb if !OSRE
        -> cmd
