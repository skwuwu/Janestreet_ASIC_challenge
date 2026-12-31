; CAN 2.0 node with the fault confinement of ISO 11898-1, on one engine: all five
; error checks, error and overload frames, TEC and REC, error passive, bus-off with
; recovery, and automatic retransmission. It sends and receives standard frames, and
; receives and acknowledges extended ones. TX on uo0, RX on ui0 (dominant = 0).
; can_node.s is the smaller node without these.
;
; Host TX words, pushed in one transaction per frame:
;   ring position of this word (0-254), number of field bits after RTR, then
;   ID[10:0], RTR, IDE, r0, DLC[3:0], data, MSB first in 16-bit words.
;   The frame is repeated until it is sent, so the host must not overwrite it
;   before its 0x0010.
; Host RX words (m = marker bits, ignore them; values below 0x40 are status words):
;   m,{ID[10:0], RTR or SRR}  m,{IDE, r0, DLC} or, extended, m,{IDE, ID[17:13]}
;   m,ID[12:1]  m,{ID[0], RTR, r1, r0, DLC}; m,data per byte; m,CRC;
;   0x0020: frame valid. A frame without it is void.
;   0x0010: our frame was sent and acknowledged.
;   Error: code, 255-TEC, 255-REC. Codes: 1 bit or form error while sending,
;     5 no acknowledge, 2 stuff or form error while receiving, 6 CRC error.
;   0x0030: bus-off (also F0); 0x0031: back on the bus after 128 x 11 recessive bits.
; Only a receiver resynchronizes, so the bits it sends have exactly BIT cycles.
; Differences from the standard: a passive receiver also waits the 8 bits of
;   suspend transmission; an error-passive node that gets no acknowledge reports nothing.
.set BIT 60                             ; 1 Mbit/s; at least 60 cycles
.pin TX 0 uo0 oinv
.pin RX 1 ui0
.pin TXL 2 uo0 in
.shift out=msb obits=16 in=msb ibits=16
.buffer tx rx
.crc width=15 poly=0x4599 residue=0 src=in
.rl src=in mode=equal len=5
.lut C0 RX TXL 6                        ; the bus is not what we drive
.lut C1 TICK RX 13                      ; TICK or bus dominant
.lut C2 RX I 9                          ; bus equals the last bit
.lut C3 TICK fall(RX) 14                 ; TICK or an edge to resynchronize on
.reg R0 BIT-1
.reg R1 255                             ; 255 - TEC
.reg R5 255                             ; 255 - REC

        T=R0
start:  MOV R4, #11                     ; join the bus after 11 recessive bits
wi:     WAIT TICK, CLR ISR -> start if !RX
        SHI RX                          ; run-length: last bit recessive
        DEC R4
        -> wi if !Z

; ---------------------------------------------------------------- idle, fetch a frame
idle:   -> rx if !RX
        -> idle if TXE
        PULL
        MOV R2, OSR                     ; ring position, for SEEK
txw1:   -> txab if !RX
        -> txw1 if TXE
        PULL
        MOV R3, OSR
txw2:   -> txab if !RX
        -> txw2 if TXE
        PULL                            ; the first 16 bits stay in the OSR
        ACC clr
        T=half, ACC on                  ; next tick: a bit boundary
        WAIT C1, TX.out=1, T=half       ; or another node's SOF, which we join
sofc:   WAIT TICK, T=half, SHI RX -> berr if C0
        MOV ISR, #1
        MOV R4, #12
arb:    WAIT TICK, T=half -> arbst if RUN
        TX.out=~S, SHO
        WAIT TICK, T=half, SHI RX -> lost if C0
        DEC R4
        -> arb if !Z
        MOV R4, R3
dat:    WAIT TICK, T=half, CLR ISR -> datst if RUN
        -> datx if !OSRE
        PULL
datx:   TX.out=~S, SHO
        WAIT TICK, T=half, SHI RX -> berr if C0
        DEC R4
        -> dat if !Z
        ACC off
        MOV R4, #15
crc:    WAIT TICK, T=half, CLR ISR -> crcst if RUN
        TX.out=~A, ACC shift
        WAIT TICK, T=half, SHI RX -> berr if C0
        DEC R4
        -> crc if !Z
        WAIT TICK, T=half -> tdel if !RUN
        TX.out=~, STUFF
        WAIT TICK, T=half -> berr if C0
        WAIT TICK, T=half
tdel:   TX.out=0
        WAIT TICK, T=half -> berr if C0         ; CRC delimiter
        WAIT TICK, T=half
        WAIT TICK, MOV R4, #8 -> nak if RX      ; ACK slot; full-bit ticks from here
te:     WAIT TICK, DEC R4 -> berr if C0         ; ACK delimiter and EOF
        -> te if !Z
        XOR R1, #0xFF                   ; TEC - 1
        -> tz if Z
        DEC R1
tz:     XOR R1, #0xFF
        MOV ISR, #0x10
        PUSH -> ifs

arbst:  TX.out=~, STUFF
        WAIT TICK, T=half -> sterr if C0
        -> arb
datst:  TX.out=~, STUFF
        WAIT TICK, T=half -> berr if C0
        -> dat
crcst:  TX.out=~, STUFF
        WAIT TICK, T=half -> berr if C0
        -> crc
txab:   SEEK R2 -> rx
lost:   T=R0 -> berr if RX              ; we sent dominant and read recessive
        SEEK R2                         ; send it again later; go on as a receiver
        MOV R3, #1 -> rbn
sterr:  -> berr if RX
        SEEK R2                         ; stuff bit overwritten in arbitration: TEC stays
        CLR R3 -> err
nak:    SEEK R2
        MOV R4, R1
        AND R4, R5
        AND R4, #0x80
        CLR R3 -> err if Z              ; error passive: TEC stays, so a lone node
        MOV R3, #5 -> err               ;   does not go bus-off
berr:   SEEK R2
        MOV R3, #1 -> err

; ---------------------------------------------------------------- receive
; R3 = field: 1 ID, 2 control, 3 control after RTR/SRR, 4 and 5 extended, 6 CRC,
; 0x80 + n: n data bytes left. R4 = bits left in it.
rx:     T=half, ACC clr
        WAIT TICK
rx1:    ACC on
        SHI RX                          ; SOF
        MOV ISR, #1
        MOV R3, #1
        MOV R4, #12
rb:     WAIT C3 -> rsy if !TICK
        -> rst if RUN
        SHI RX
rbn:    DEC R4
        -> rb if !Z
        MOV R2, ISR
        PUSH -> rz if !I
        MOV ISR, #1 -> rf               ; marker whose last bit is the last bit received,
rz:     MOV ISR, #2                     ;   for the stuff check
rf:     MOV R4, R3
        AND R4, #0x80
        -> fdat if !Z
        XOR R3, #1
        -> fid if Z
        XOR R3, #3
        -> fctl if Z
        XOR R3, #1
        -> fctr if Z
        XOR R3, #7
        -> fe1 if Z
        XOR R3, #1
        -> fe2 if Z

        WAIT TICK -> rdel if !RUN       ; after the CRC
        STUFF -> rerr if C2
        WAIT TICK
rdel:   T=half -> rerr if !RX           ; CRC delimiter
        -> rnak if !CRCM
        WAIT TICK, TX.out=1, T=half     ; acknowledge
        WAIT TICK, T=half
        WAIT TICK, TX.out=0, T=half
        MOV R4, #7                      ; ACK delimiter and six EOF bits
re:     WAIT TICK, DEC R4 -> rerr if !RX
        -> re if !Z
        MOV R4, R5
        AND R4, #0x80
        -> rbig if Z
        XOR R5, #0xFF                   ; REC - 1
        -> ry if Z
        DEC R5
ry:     XOR R5, #0xFF -> rok
rbig:   MOV R5, #136                    ; error passive: back to 119
rok:    MOV ISR, #0x20
        PUSH
        WAIT TICK -> ovl if !RX         ; last EOF bit

; ---------------------------------------------------------------- intermission
ifs:    WAIT TICK, CLR ISR -> ovl if !RX
        SHI RX
        WAIT TICK -> ovl if !RX
        WAIT TICK, ACC clr -> rx1 if !RX        ; dominant third bit: SOF
        MOV R4, R1
        AND R4, R5
        AND R4, #0x80
        -> idle if !Z
        MOV R4, #8                      ; error passive: suspend transmission
su:     WAIT C1 -> rx if !RX
        DEC R4
        -> su if !Z
        -> idle

rsy:    T=half -> rb                    ; edge: the next tick is a bit center
rst:    STUFF -> rerr if C2
        -> rb
fid:    MOV R3, #2
        MOV R4, #6
        AND R2, #1
        -> rb if Z
        MOV R3, #3 -> rb
fctr:   AND R2, #0x20
        -> fcrc if Z                    ; remote frame
        MOV R3, #4
        MOV R4, #12 -> rb
fe1:    MOV R3, #5 -> fby
fe2:    MOV R4, R2
        AND R4, #0x40
        -> fcrc if !Z
fctl:   MOV R3, R2
        AND R2, #8
        -> f8 if !Z
        AND R3, #7
        -> fcrc if Z
        XOR R3, #0x80 -> fby
f8:     MOV R3, #0x88
fby:    MOV R4, #8 -> rb
fdat:   DEC R3
        MOV R4, R3
        AND R4, #0x0F
        -> fby if !Z
fcrc:   MOV R3, #6
        MOV R4, #15 -> rb
rnak:   WAIT TICK, T=half               ; no acknowledge; the flag follows the
        WAIT TICK                       ;   ACK delimiter
        WAIT TICK, MOV R3, #6 -> err

; ---------------------------------------------------------------- error and overload
; Entered at a bit center. R3 = code, 0 for no count and no report.
rerr:   MOV R3, #2
err:    T=half, MOV R4, R1
        AND R4, R5
        AND R4, #0x80
        -> act if !Z
        WAIT TICK, TX.out=0, T=half     ; passive flag: six recessive bits
        MOV R4, #6
pw:     WAIT TICK, DEC R4
        -> pw if !Z
        -> cnt
ovl:    T=half, CLR R3
act:    WAIT TICK, TX.out=1, T=half     ; active flag: six dominant bits
        WAIT TICK
cnt:    XOR R3, #0
        -> cx if Z
        MOV R2, R3
        AND R2, #1
        -> at8 if !Z
        MOV R4, #1 -> addr
at8:    MOV R4, #8                      ; TEC + 8
addt:   DEC R1
        DEC R4
        -> addt if !Z
        MOV OSR, R1
        -> off if S                     ; above 255
cx:     -> dm if TXL                    ; not in an active flag
        MOV R4, #5
fl:     WAIT TICK, DEC R4 -> fbe if C0
        -> fl if !Z
        T=half
        WAIT TICK, TX.out=0, T=half
        WAIT TICK, MOV R2, R3 -> rec if RX      ; first bit after the flag
        AND R2, #2
        -> rx8 if !Z
        MOV R4, #7 -> dl
rx8:    MOV R4, #8                      ; REC + 8, up to 255
addr:   XOR R5, #0
        -> cx if Z
        DEC R5
        DEC R4
        -> addr if !Z
        -> cx
fbe:    TX.out=0 -> big8                ; our dominant flag does not reach the bus
dm:     MOV R4, #8
dl:     WAIT TICK, DEC R4 -> rec if RX
        -> dl if !Z
big8:   MOV R2, R3                      ; eight more dominant bits
        AND R2, #1
        -> at8 if !Z
        -> rx8
rec:    XOR R3, #0
        -> r0 if Z
        MOV ISR, R3
        PUSH
        MOV ISR, R1
        PUSH
        MOV ISR, R5
        PUSH
r0:     MOV R4, #7                      ; rest of the delimiter
dlm:    WAIT TICK, DEC R4 -> err if !RX
        -> dlm if !Z
        -> ifs

off:    TX.out=0, FLAG set 0
        MOV ISR, #0x30
        PUSH
        MOV R5, #128
o1:     MOV R4, #11
o2:     WAIT TICK, DEC R4 -> o1 if !RX
        -> o2 if !Z
        DEC R5
        -> o1 if !Z
        MOV R1, #255
        MOV R5, #255
        MOV ISR, #0x31
        PUSH -> start
