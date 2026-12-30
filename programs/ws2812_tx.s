; WS2812B (NeoPixel) LED chain transmitter, 800 kbit/s, one data pin.
; Each host word is one byte in bits 7:0, sent MSB first (G, R, B per LED).
; A bit is three equal parts of about 0.42 us: high, data, low. So a 0 is high
; for one part and a 1 for two. The line stays low while the TX FIFO is empty.
; The host leaves it empty for the latch time (280 us) between LED frames, and
; must not leave it empty that long inside one.
.set PART 25                            ; clock cycles per third of a bit
.pin D 0 uo0
.shift out=msb obits=8 autopull
.reg R0 PART-1

        D.out=0
idle:   WAIT !OSRE, T=R0
bit:    D.out=1, T=R0                   ; every bit starts with a high part
        WAIT TICK, D.out=S, SHO         ; middle part: the data bit
        WAIT TICK, D.out=0              ; last part: low
        WAIT TICK -> bit if !OSRE       ; next bit, or the next byte from the FIFO
        -> idle
