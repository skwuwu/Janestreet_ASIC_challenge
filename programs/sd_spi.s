; SD card host in SPI mode. The engine does commands with CRC7, responses, and
; 512-byte data blocks with CRC16, tokens and busy; the host does card setup and
; addresses. SCK uo0, MOSI uo1, CS uo2, MISO ui0 (pull-up). R0 = half SCK period - 1:
; start at 400 kHz, then the host rewrites R0 for up to 7.5 MHz.
; Host words: {read[15], write[14], long[13], 01, index[5:0]}, then the argument
;   high and low word. For a write, 256 data words follow.
; RX words: R1 (0x00FF: no response). long: two more words (R3/R7). After R1 = 0:
;   read: 256 data words, then 1 (CRC16 good) or 0 (CRC16 bad). A
;     missing start token gives the single word 2.
;   write: {status[3:1], 1}, 5 = accepted, 0xB = CRC error, 0xD = write error, 2 = no
;     answer, sent when the card is no longer busy; 3 = still busy at the timeout.
; SCK pauses when a FIFO is empty or full, so a slow host only slows the card down.
; The host gives 74 clocks with CS high by sending the word 0 first.
.set HALF 75                            ; 400 kHz
.set LIMIT 30                           ; token and busy timeout, units of 65536 SCK periods
.pin SCK 0 uo0
.pin MOSI 1 uo1
.pin CS 2 uo2
.pin MISO 3 ui0
.shift out=msb obits=16 in=msb ibits=16
.crc width=16 poly=0x1021 residue=0 src=both
.crc bank=1 width=7 poly=0x09 residue=0
.reg R0 HALF-1
.reg R1 0xC000

        SCK.out=0, CS.out=1, T=R0
        MOSI.out=1
idle:   WAIT !TXE, PULL
        MOV R2, OSR
        XOR R2, #0
        -> cmd if !Z
        MOV R3, #80                     ; word 0: power-up clocks
clk:    WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, DEC R3
        -> clk if !Z
        -> idle
cmd:    CS.out=0, ACC off
        MOV R3, #8
skip:   SHO                             ; the flags are not sent
        DEC R3
        -> skip if !Z
        ACC bank1
        ACC clr
        ACC on
        MOV R3, #40
cbit:   -> c1 if !OSRE
        WAIT !TXE, PULL, T=R0
c1:     MOSI.out=S, SHO
        WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, DEC R3
        -> cbit if !Z
        ACC off
        MOV R3, #7
crc:    MOSI.out=A, ACC shift
        WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, DEC R3
        -> crc if !Z
        MOSI.out=1, MOV R3, #81         ; end bit, then R1 within eight bytes
r1w:    WAIT TICK, SCK.out=1, DEC R3 -> r1s if !MISO
        WAIT TICK, SCK.out=0 -> r1w if !Z
        MOV ISR, #0xFF                  ; no response
        PUSH -> end
r1s:    MOV R3, #7
r1b:    WAIT TICK, SCK.out=0
        WAIT TICK, SCK.out=1, SHI MISO
        DEC R3
        -> r1b if !Z
        WAIT TICK, SCK.out=0
        MOV R4, ISR
        PUSH
        MOV OSR, R2                     ; flags: read, write, long
        SHO
        SHO
        -> data if !S
        MOV R3, #32
ext:    WAIT TICK, SCK.out=1, SHI MISO
        WAIT TICK, SCK.out=0, DEC R3
        -> ext if !ISRF
        WAIT !RXF, PUSH, T=R0
        XOR R3, #0
        -> ext if !Z
data:   XOR R4, #0
        -> end if !Z                    ; R1 reports an error
        AND R2, R1
        -> end if Z
        ACC bank0
        ACC clr
        MOV OSR, R2
        MOV R5, #LIMIT
        CLR R4
        -> wr if !S

; ---------------------------------------------------------------- read a block
tok:    WAIT TICK, SCK.out=1, DEC R4 -> tokd if !MISO   ; the last bit of token 0xFE
        WAIT TICK, SCK.out=0 -> tok if !Z
        DEC R5
        -> tok if !Z
none:   MOV ISR, #2
        PUSH -> end
tokd:   MOV R4, #0xFF                   ; 256 words, then 16 CRC bits
        ACC on
        WAIT TICK, SCK.out=0
rbit:   WAIT TICK, SCK.out=1, SHI MISO
        WAIT TICK, SCK.out=0 -> rbit if !ISRF
        WAIT !RXF, PUSH, T=R0
        DEC R4
        -> rbit if !Z
rlst:   WAIT TICK, SCK.out=1, SHI MISO  ; word 256
        WAIT TICK, SCK.out=0 -> rlst if !ISRF
        WAIT !RXF, PUSH, T=R0
rcrc:   WAIT TICK, SCK.out=1, SHI MISO
        WAIT TICK, SCK.out=0 -> rcrc if !ISRF
        CLR ISR -> rbad if !CRCM
        MOV ISR, #1
rbad:   WAIT !RXF, PUSH -> end

; ---------------------------------------------------------------- write a block
wr:     MOV R3, #15                     ; one byte gap, then token 0xFE
wgap:   WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, DEC R3
        -> wgap if !Z
        MOSI.out=0
        WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, ACC on
        MOV R4, #0xFF
        CLR R3
wword:  WAIT !TXE, PULL, T=R0
wbit:   MOSI.out=S, SHO
        WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0 -> wbit if !OSRE
        DEC R4
        -> wword if !Z
        XOR R3, #1                      ; once more for word 256
        MOV R4, #1
        -> wword if !Z
        ACC off
        MOV R3, #16
wcrc:   MOSI.out=A, ACC shift
        WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, DEC R3
        -> wcrc if !Z
        MOSI.out=1, MOV R3, #32
wtok:   WAIT TICK, SCK.out=1, DEC R3 -> wtd if !MISO    ; data response xxx0sss1
        WAIT TICK, SCK.out=0 -> wtok if !Z
        -> none
wtd:    MOV R3, #4
wtb:    WAIT TICK, SCK.out=0
        WAIT TICK, SCK.out=1, SHI MISO
        DEC R3
        -> wtb if !Z
        CLR R4
        WAIT TICK, SCK.out=0
busy:   WAIT TICK, SCK.out=1, DEC R4 -> rdy if MISO
        WAIT TICK, SCK.out=0 -> busy if !Z
        DEC R5
        -> busy if !Z
        MOV ISR, #3
rdy:    PUSH                            ; ready: finish the byte before CS rises
        WAIT TICK, SCK.out=0, MOV R3, #7
fin:    WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, DEC R3
        -> fin if !Z

end:    WAIT TICK, SCK.out=0, MOV R3, #8        ; eight clocks with CS high
        CS.out=1
ecl:    WAIT TICK, SCK.out=1
        WAIT TICK, SCK.out=0, DEC R3
        -> ecl if !Z
        -> idle
