; IEEE 1149.1 (JTAG) controller: the chip drives TCK, TMS and TDI and samples
; TDO. The host walks the TAP state machine; the firmware clocks bits.
;
; Host words (LSB first): a header, then ceil(n/16) data words.
;   header {n[12:0], a, cap, walk}, n = TCK cycles (1-8191)
;     walk = 1  TMS walk: the data bits go to TMS, TDI holds a.
;     walk = 0  scan: the data bits go to TDI with TMS low, except that the
;               last bit is clocked with TMS = a (1 leaves Shift-xR for
;               Exit1-xR).
;     cap = 1   TDO is returned: the bit sampled on each rising edge, 16 per
;               RX word, the last word right-aligned with only the rest.
;
; TCK idles low. TDI and TMS change after falling edges, and TDO is sampled at
; rising edges (the target launched it on the falling edge before). TCK stops
; low while the TX FIFO is empty or the RX FIFO is full, so the host sets the
; pace and nothing is lost. R0 = half TCK period - 1, at least 3 (the last bit
; of a scan spends three rows in the low phase).
;
; OSR and ISR shift together, so the OSR runs empty exactly when the ISR is
; full: one stall row per loop waits for both the next data word and room for
; the TDO bits. The 1-bit CRC register, never accumulating, holds a and drives
; it onto a pin.
.set HALF 5
.pin TCK 0 uo0
.pin TMS 1 uo1
.pin TDI 2 uo2
.pin TDO 3 ui0
.shift out=lsb obits=16 in=lsb ibits=16 autopush
.crc width=1 poly=1
.lut C0 ISRF TXE 1                      ; room for TDO and a data word to load
.reg R0 HALF

        TCK.out=0, T=R0
cmd:    WAIT !TXE, PULL                 ; header
        MOV R3, OSR                     ; keep walk, cap
        SHO
        SHO
        ACC clr -> ha if !S
        ACC set
ha:     SHO
        MOV R4, OSR                     ; n
        CLR OSR                         ; the data words follow
        MOV R5, R3
        AND R5, #1
        -> walk if !Z
        TMS.out=0, AND R3, #2
        -> sc if !Z

; ---------------------------------------------------------------- scan, TDO dropped
sn:     WAIT TICK, TCK.out=0 -> snp if OSRE       ; falling edge
snd:    TDI.out=S, DEC R4
        -> snl if Z
        WAIT TICK, TCK.out=1, SHO -> sn         ; rising edge: the target samples
snl:    TMS.out=A                               ; last bit
        WAIT TICK, TCK.out=1, SHO -> ndone
snp:    WAIT C0, PULL, T=R0 -> snd

; ---------------------------------------------------------------- scan, TDO returned
sc:     WAIT TICK, TCK.out=0 -> scp if OSRE
scd:    TDI.out=S, DEC R4
        -> scl if Z
        WAIT TICK, TCK.out=1, SHX TDO -> sc     ; rising edge: sample TDO
scl:    TMS.out=A
        WAIT TICK, TCK.out=1, SHX TDO -> cdone
scp:    WAIT C0, PULL, T=R0 -> scd

; ---------------------------------------------------------------- TMS walk
walk:   TDI.out=A, AND R3, #2
        -> wc if !Z
wn:     WAIT TICK, TCK.out=0 -> wnp if OSRE
wnd:    TMS.out=S, DEC R4
        WAIT TICK, TCK.out=1, SHO -> wn if !Z
        -> ndone
wnp:    WAIT C0, PULL, T=R0 -> wnd

wc:     WAIT TICK, TCK.out=0 -> wcp if OSRE
wcd:    TMS.out=S, DEC R4
        WAIT TICK, TCK.out=1, SHX TDO -> wc if !Z
        -> cdone
wcp:    WAIT C0, PULL, T=R0 -> wcd

; ---------------------------------------------------------------- end of a command
; An empty OSR means n is a multiple of 16 and autopush has the last word;
; otherwise the rest is pushed right-aligned.
cdone:  WAIT TICK, TCK.out=0 -> cmd if OSRE
        WAIT !RXF, PUSH -> cmd
ndone:  WAIT TICK, TCK.out=0 -> cmd
