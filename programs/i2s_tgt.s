; I2S target, full duplex: follows the BCLK and WS of a codec or another controller, so
; the sample rate is exactly that of the other side.
;
; BCLK ui0, WS ui1 (0 = left), DIN ui2, DOUT uo0. Philips format, as in i2s_ctrl.s.
; Host words and lost words as in i2s_ctrl.s. SLOTW words of 16 bits are moved for each
; channel; a longer slot is filled with zeros and its rest ignored. A slot must not be
; shorter. Starts with the first left sample after the first host word.
; DOUT changes 4 cycles after the falling edge. BCLK up to 3.1 MHz (half period >= 9).
.set SLOTW 1
.set FRAME 2*SLOTW
.pin BCK 0 ui0
.pin WS 1 ui1
.pin DIN 2 ui2
.pin DOUT 3 uo0
.shift out=msb obits=16 in=msb ibits=16
.buffer tx rx
.lut C0 WS Z 0b0110                     ; WS shows the channel in R4 (Z: left)

        WAIT !TXE, PULL
        WAIT WS
        MOV R4, #1
        XOR R4, #1
wait:   WAIT fall(BCK), DOUT.out=0
        WAIT rise(BCK)
new:    -> wait if !C0
        MOV R5, #SLOTW
bit:    WAIT fall(BCK), DOUT.out=S -> last if OSRL
        WAIT rise(BCK), SHX DIN -> bit
last:   ADD R2, #0
        -> quiet if !Z
        PULL -> miss if TXE
rx:     ADD R3, #0
        WAIT rise(BCK), SHI DIN -> drop if !Z
        PUSH -> next if !RXF
        MOV R3, #FRAME-1
next:   DEC R5
        -> bit if !Z
        XOR R4, #1 -> new
drop:   DEC R3
        CLR ISR -> next
miss:   MOV R2, #FRAME
quiet:  DEC R2
        MOV OSR, #0 -> rx
