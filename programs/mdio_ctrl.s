; MDIO controller (station management), IEEE 802.3 Clause 22, up to 2.5 MHz.
; MDC on uo0, MDIO on uio0 with an external pull-up.
; Host words: the 16 header bits as sent {ST=01, OP, PHYAD[4:0], REGAD[4:0], TA=10},
;   then, for a write (OP=01), the data word. A read (OP=10) returns the data word.
; F0 is set when no PHY drove the turnaround bit of a read (data is then 0xFFFF).
; The 32-bit preamble is sent before every frame.
.set HALF 12                            ; cycles per half MDC period (2.5 MHz)
.pin MDC 0 uo0
.pin MDIO 1 uio0
.shift out=msb obits=16 in=msb ibits=16
.reg R0 HALF-1
.reg R1 0x2000                          ; header bit OP[1]: read

        MDC.out=0, MDIO.oe=0
idle:   WAIT !TXE, PULL
        MOV R3, OSR
        MOV R2, #32
        MDIO.out=1, MDIO.oe=1, T=R0
pre:    WAIT TICK, MDC.out=1
        WAIT TICK, MDC.out=0, DEC R2
        -> pre if !Z
        MOV R2, #14
hdr:    MDIO.out=S, SHO                 ; data changes after the falling edge
        WAIT TICK, MDC.out=1
        WAIT TICK, MDC.out=0, DEC R2
        -> hdr if !Z
        AND R3, R1
        -> rd if !Z
        MOV R2, #18                     ; write: turnaround 10 and 16 data bits
wb:     -> wb1 if !OSRE
        WAIT !TXE, PULL, T=R0           ; MDC pauses low if the host is late
wb1:    MDIO.out=S, SHO
        WAIT TICK, MDC.out=1
        WAIT TICK, MDC.out=0, DEC R2
        -> wb if !Z
        MDIO.oe=0 -> idle
rd:     MDIO.oe=0
        WAIT TICK, MDC.out=1            ; turnaround: released
        WAIT TICK, MDC.out=0
        WAIT TICK, MDC.out=1 -> rd0 if !MDIO    ; turnaround: the PHY drives 0
        FLAG set 0
rd0:    WAIT TICK, MDC.out=0
rb:     WAIT TICK, MDC.out=1, SHI MDIO  ; sampled as MDC rises
        WAIT TICK, MDC.out=0 -> rb if !ISRF
        PUSH
        WAIT TICK, MDC.out=1            ; one idle clock: the PHY may hold the last bit
        WAIT TICK, MDC.out=0 -> idle    ; for 300 ns after the rising edge
