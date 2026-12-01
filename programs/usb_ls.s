; Low-speed USB (1.5 Mbit/s) packet transceiver on one engine: the link layer
; only. Firmware handles SYNC, NRZI, bit stuffing, EOP and the CRC16 of data
; packets. The host handles PIDs, CRC5 and transactions. Handshake replies
; within the USB turnaround time are out of reach over the host interface, so
; this is a packet sender, receiver and sniffer, not a USB function.
;
; D+ on uio0 and D- on uio1, driven directly (series resistors and the 1.5 k
; pull-up are external). Idle is J (D+ low, D- high); SE0 drives both low.
;
; Host TX words: header {crc16[7], bits[6:0]}, where bits is the number of
;   bits after the PID and crc16 = 1 appends the inverted CRC16 of those bits.
;   Then the packet LSB first, two bytes per word, PID in the low byte of the
;   first word. Tokens carry their CRC5 from the host (bits = 16); handshakes
;   are bits = 0; a zero-length data packet is 0x80. The host keeps the TX
;   FIFO fed while a packet is sent (an empty FIFO sets the TX underflow flag).
; TX done: status 0x8080.
; RX words: one byte per word (PID, payload, CRC bytes as received), then
;   status 0x8000 | crc16_ok, or 0x8002 when a stuff error (seven 1s) ends
;   the packet. crc16_ok is meaningful for data packets only.
;   The bytes are bit-reversed (the first bit on the wire is bit 7): only an
;   MSB-first ISR can push a 16-bit status word that no data byte can match,
;   so the host reverses the bytes.
;
; Timing: R0 = cycles per bit - 1 (39 at 60 MHz). Transmitting, ticks mark bit
; boundaries and every edge comes one cycle after its tick. Receiving, the
; firmware re-centres the timer on every transition (T=half on the edge) and
; samples at bit centres; there is no hardware resync, so the node's own edges
; never disturb its transmit timing. The previous line state lives in the
; program counter (rj, rk): after J the received bit is the level of D-, after
; K the level of D+.
.set BIT 40
.pin DP 0 uio0
.pin DM 1 uio1
.shift out=lsb obits=16 in=msb ibits=8 autopush
.crc width=16 poly=0x8005 residue=0x800D src=both
.rl src=in mode=ones len=6
.lut C0 TICK DP 14                      ; after J: centre tick, or K arrived
.lut C1 TICK DP 13                      ; after K: centre tick, or D+ fell
.lut C2 DP DM 1                         ; SE0
.trap ISRF -> pid                       ; first received byte (the PID) is complete
.reg R0 BIT-1
.reg R1 0x8000

        DM.out=1, T=R0                  ; out values for J, driven only when sending
idle:   -> rx if DP                     ; K: start of SYNC
        -> idle if TXE
        -> tx

; ---------------------------------------------------------------- receive
rx:     T=half, STUFF                   ; re-centre on the edge; run-length 0
        WAIT TICK, CLR ISR              ; centre of the first K
hk:     WAIT C1 -> hke if !DP           ; SYNC is K J K J K J K K
        SHI DP                          ; K K: the last SYNC bit, a 1, feeds the run-length
        CLR ISR
        TRAP on -> rk
hke:    T=half
        WAIT TICK -> rend if C2         ; SE0: not a packet
        WAIT C0 -> hje if DP
        -> idle                         ; J J: not a SYNC
hje:    T=half
        WAIT TICK -> hk

pid:    ACC set                         ; trap: PID pushed, CRC16 covers the rest
        ACC on
        -> rk if DP
rj:     WAIT C0 -> rje if DP            ; after J
        -> reop if C2
        -> rerr if RUN                  ; a seventh 1: stuff error
        SHI DM -> rj                    ; no transition: 1
rje:    T=half -> rjs if RUN
        WAIT TICK, SHI DM -> rk         ; transition: 0
rjs:    WAIT TICK, STUFF -> rk          ; stuff bit after six 1s
rk:     WAIT C1 -> rke if !DP           ; after K
        -> rerr if RUN
        SHI DP -> rk                    ; no transition: 1
rke:    T=half -> rks if RUN
        WAIT TICK -> reop if C2
        SHI DP -> rj                    ; transition: 0
rks:    WAIT TICK, STUFF -> rj

rerr:   MOV ISR, R1
        XOR ISR, #2 -> reo1
reop:   MOV ISR, R1 -> reo1 if !CRCM    ; drops a partial byte
        XOR ISR, #1
reo1:   PUSH
        TRAP off
rend:   WAIT DM, ACC off -> idle        ; J after the SE0

; ---------------------------------------------------------------- transmit
tx:     PULL                            ; header
        MOV R2, OSR
        WAIT !TXE, PULL                 ; PID and the first byte
        DP.oe=1, DM.oe=1, T=R0          ; drive J
        MOV R3, #7
sync:   WAIT TICK
        DP.out=~, DM.out=~, DEC R3      ; SYNC: seven 0s
        -> sync if !Z
        WAIT TICK, MOV R4, #5           ; and a 1: five more 1s before a stuff bit
        MOV R5, #1                      ; phase: PID
        MOV R3, #8
tbit:   WAIT TICK -> t1 if S
        DP.out=~, DM.out=~, SHO         ; 0: transition
        MOV R4, #6 -> tcnt
t1:     SHO                             ; 1: no transition
        DEC R4
        -> tcnt if !Z
        WAIT TICK                       ; stuff bit
        DP.out=~, DM.out=~, MOV R4, #6
tcnt:   DEC R3
        -> tnext if !Z
        DEC R5
        -> tend if !Z
        ACC set                         ; PID sent: CRC16 over the rest
        ACC on
        XOR R3, R2
        AND R3, #0x7F
        -> tend if Z                    ; no bits after the PID
tnext:  -> tbit if !OSRE
        PULL -> tbit
tend:   ACC off
        AND R2, #0x80
        -> teop if Z
        ACC inv                         ; CRC16, inverted, MSB first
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
        DP.oe=0, DM.oe=0, MOV ISR, R1
        XOR ISR, #0x80
        PUSH -> idle
