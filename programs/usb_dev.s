; Low-speed USB device (1.5 Mbit/s): the engine answers the bus by itself, within the
; turnaround time. It checks addresses, CRC5 and CRC16, sends ACK, NAK, STALL and data
; packets, and repeats data the USB host did not acknowledge. The MCU behind the chip
; ("MCU" below) decodes requests and prepares packets, without a time limit.
; Endpoints: 0 (control) and 1 (interrupt IN, or OUT).
; D+ uio0, D- uio1 (series resistors and the 1.5 k pull-up on D- are external).
;
; IN packets wait in two mailboxes in the TX ring: endpoint 0 in buffer rows 0-1,
; endpoint 1 in rows 2-3 (of engine 0). Before it switches the pull-up on, the MCU
; pushes 16 zero words; later it writes rows with the buffer write command, the row
; with the tag last.
;   word 0: tag. The packet is valid if, for endpoint 0, tag = 1 + the number of SETUP
;     and IN0 events so far (16 bits), or, for endpoint 1, bit 0 = 1 for the first
;     packet and then alternating. No valid packet: the engine answers NAK.
;   word 1: PID byte: 0xC3 DATA0, 0x4B DATA1, 0x1E STALL (endpoint 0: IN and OUT)
;   word 2: number of payload bits (0-64); words 3-6: payload, low byte first
; So a delivered packet cannot go out twice, and a late answer to an old request not at
; all. The endpoint 1 tag starts again at 1 after a bus reset or an address change.
;
; RX words, bytes with the first bit on the wire as bit 7 (the MCU reverses them):
;   0x101 SETUP, 0x102 OUT0, 0x103 OUT1: bytes follow (payload and CRC16), then
;     0x142 (DATA0) or 0x151 (DATA1): good and acknowledged. Without it the bytes
;     before the next word above 0xFF are to be dropped. The MCU also drops an OUT
;     packet that repeats the last toggle.
;   0x105 IN0, 0x106 IN1: the host has acknowledged the mailbox packet.
;   0x107 bus reset: address 0. The device address is R1: the MCU writes the
;     address there, bit-reversed as a byte, after the IN0 event of SET_ADDRESS.
; R5 = expected endpoint 0 tag. SIG0: data packet expected, SIG1, SIG2: ACK for endpoint
; 0, 1 expected. The receiver is the one of usb_ls.s: line state in the program counter.
.set BIT 40
.pin DP 0 uio0
.pin DM 1 uio1
.shift out=lsb obits=16 in=msb ibits=8
.crc width=16 poly=0x8005 residue=0x800D src=both
.crc bank=1 width=5 poly=0x05 residue=0x0C
.rl src=in mode=ones len=6
.buffer tx rx
.timeout 30000 watchdog                 ; hung firmware leaves the bus after 1 ms
.lut C0 TICK DP 14                      ; after J: centre tick, or K arrived
.lut C1 TICK DP 13                      ; after K: centre tick, or D+ fell
.lut C2 DP DM 1                         ; SE0
.trap ISRF -> byte
.reg R0 BIT-1
.reg R5 1

        DM.out=1, T=R0
idle:   KICK -> rx if DP                ; K: start of SYNC
        -> idle if !C2
        MOV ISR, #BIT*5//2              ; SE0: keep-alive, or a reset after 5 bits
se0:    DEC ISR -> idle if !C2
        -> se0 if !Z
        CLR R1
        MOV R2, #8
        SIG clear 0
        SIG clear 1
        SIG clear 2
rst:    KICK -> rst if C2
        -> event

; ---------------------------------------------------------------- receive bits
rx:     T=half, STUFF
        WAIT TICK, CLR OSR              ; OSR empty: the PID comes first
hk:     WAIT C1 -> hke if !DP           ; SYNC is K J K J K J K K
        SHI DP
        CLR ISR
        TRAP on -> rk
hke:    T=half
        WAIT TICK -> idle if C2
        WAIT C0 -> hje if DP
        -> idle
hje:    T=half
        WAIT TICK -> hk

byte:   -> bpid if OSRE                 ; trap: eight bits are in the ISR
        -> bsto if !S
        -> bful if RXF
        PUSH
bret:   TRAP on -> rk if DP
rj:     WAIT C0 -> rje if DP            ; after J
        -> reop if C2
        -> rerr if RUN
        SHI DM -> rj
rje:    T=half -> rjs if RUN
        WAIT TICK, SHI DM -> rk
rjs:    WAIT TICK, STUFF -> rk
rk:     WAIT C1 -> rke if !DP           ; after K
        -> rerr if RUN
        SHI DP -> rk
rke:    T=half -> rks if RUN
        WAIT TICK -> reop if C2
        SHI DP -> rj
rks:    WAIT TICK, STUFF -> rj

bful:   SIG clear 0                     ; no room: drop the packet, no ACK
        MOV OSR, #0
bsto:   MOV R3, R2                      ; token bytes: R3, R2
        MOV R2, ISR
bclr:   CLR ISR -> bret
bpid:   MOV R4, ISR
        AND ISR, #0x40
        ACC bank1 -> btok if Z          ; a token
        ACC bank0
        MOV OSR, #1 -> bcrc if SIG0     ; data for us: bytes go to the MCU
btok:   MOV OSR, #0
bcrc:   ACC set
        ACC on -> bclr

; ---------------------------------------------------------------- end of packet
rerr:   TRAP off                        ; stuff error
        SIG clear 0
        SIG clear 1
        SIG clear 2
rend:   KICK -> rend if DP
        -> idle
reop:   TRAP off
        MOV ISR, #BIT*3//2
rsj:    DEC ISR -> rj0 if DM
        -> rsj if !Z
        -> idle                         ; a long SE0
rj0:    T=R0, ACC off -> idle if OSRE   ; J: the answer starts 2 to 4 bits from here
        SIG clear 0 -> data if SIG0
        SIG clear 1 -> ack0 if SIG1
        SIG clear 2 -> ack1 if SIG2
tok:    -> idle if !CRCM
        MOV ISR, R3
        MATCH R1, #0xFE
        AND R2, #0xE0 -> idle if !Z     ; another address
        XOR R4, #0x96 -> idle if !Z     ; endpoints 2-15
        XOR R4, #0x22 -> in if Z
        XOR R4, #0x33 -> setup if Z
        AND R3, #1 -> idle if !Z        ; none of IN, SETUP, OUT
        MOV ISR, #0xFF
        ADD ISR, #3 -> head if Z
        ADD ISR, #1 -> head
setup:  MOV R2, #1                      ; R2 = 1 until the data packet: SETUP
        CLR R3
        MOV ISR, #0xFF
        ADD ISR, #2
head:   -> idle if RXF
        SIG set 0
        PUSH -> idle

ack0:   MOV ISR, R4
        XOR ISR, #0x4B
        -> tok if !Z                    ; no ACK: the packet stays valid
        MOV R2, #6
        ADD R5, #1 -> event
ack1:   MOV ISR, R4
        XOR ISR, #0x4B
        -> tok if !Z
        MOV R2, #7
        XOR R1, #1
event:  MOV ISR, #0xFF
event1: ADD ISR, #1
        DEC R2
        -> event1 if !Z
evw:    KICK -> evw if RXF
        PUSH -> idle

data:   -> idle if !CRCM
        MOV ISR, R4
        XOR ISR, #0xC3
        XOR ISR, #0x11 -> dpid if Z
        -> idle if !Z
dpid:   ADD R2, #0
        ADD R3, #0 -> dset if !Z
        SEEK #0 -> dack if !Z           ; OUT0: the MCU may have refused the request
        WAIT !TXE, PULL
        MOV R2, OSR
        XOR R2, R5
        -> dack if !Z
        WAIT !TXE, PULL
        MOV R2, OSR
        XOR R2, #0x1E
        MOV R2, #0x1E -> tx if Z
        -> dack
dset:   -> idle if RXF
        ADD R5, #1
dack:   -> idle if RXF
        MOV ISR, R4
        ADD ISR, #127
        PUSH
        MOV R2, #0xD2 -> tx

in:     AND R3, #1
        SEEK #0 -> in0 if Z
        SEEK #8
        WAIT !TXE, PULL
        MOV R2, OSR
        XOR R2, R1
        AND R2, #1
        -> nak if Z
        SIG set 2 -> in2
in0:    WAIT !TXE, PULL
        MOV R2, OSR
        XOR R2, R5
        -> nak if !Z
        SIG set 1
in2:    WAIT !TXE, PULL
        MOV R2, OSR -> tx
nak:    MOV R2, #0x5A

; ---------------------------------------------------------------- transmit; R2 = PID
tx:     WAIT TICK, DP.oe=1, DM.oe=1     ; drive J
        MOV R3, #7
sync:   WAIT TICK
        DP.out=~, DM.out=~, DEC R3
        -> sync if !Z
        WAIT TICK, MOV R4, #5
        MOV OSR, R2
        MOV R3, #8
tbit:   WAIT TICK -> t1 if S
        DP.out=~, DM.out=~, SHO         ; 0: transition
        MOV R4, #6 -> tcnt
t1:     SHO
        DEC R4
        -> tcnt if !Z
        WAIT TICK                       ; stuff bit
        DP.out=~, DM.out=~, MOV R4, #6
tcnt:   DEC R3
        ADD R2, #0 -> tnext if !Z
        AND R2, #1 -> tcrc if Z         ; the payload is done
        ACC bank0 -> teop if Z          ; a handshake
        ACC set
        ACC on
        WAIT !TXE, PULL
        MOV R3, OSR
        CLR R2
        ADD R3, #0
        -> tcrc if Z
        WAIT !TXE, PULL -> tbit
tnext:  -> tbit if !OSRE
        WAIT !TXE, PULL -> tbit
tcrc:   ACC off
        ACC inv
        MOV R3, #16
tc:     WAIT TICK -> tc1 if ACC
        DP.out=~, DM.out=~, ACC shift
        MOV R4, #6 -> tcc
tc1:    ACC shift
        DEC R4
        -> tcc if !Z
        WAIT TICK
        DP.out=~, DM.out=~, MOV R4, #6
tcc:    DEC R3
        -> tc if !Z
teop:   WAIT TICK
        DP.out=0, DM.out=0              ; EOP: SE0 for two bits, then J
        WAIT TICK
        WAIT TICK
        DM.out=1
        WAIT TICK
        DP.oe=0, DM.oe=0 -> idle
