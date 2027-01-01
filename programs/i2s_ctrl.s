; I2S controller, full duplex: makes BCLK and WS, sends and receives at the same time.
;
; BCLK uo0, WS uo1 (0 = left), DOUT uo2, DIN ui0. Philips format: MSB first, one BCLK
; after WS changes; data changes on falling and is sampled on rising edges.
; Host words: left, right, left, ... SLOTW words of 16 bits for each channel, high word
; first (1: 16-bit slots, 2: 32-bit slots for 24 or 32-bit samples). RX words alike.
; BCLK starts with the first host word. If a word is missing, one frame of silence goes
; out in its place (TX underflow flag); if the host does not read, whole frames are
; dropped (RX overflow flag). Left and right never swap.
; BCLK period LOW + HIGH cycles, each at least 9. 39: 48.08 kHz with 16-bit slots.
.set LOW 20
.set HIGH 19
.set SLOTW 1
.set FRAME 2*SLOTW
.pin BCK 0 uo0
.pin WS 1 uo1
.pin DOUT 2 uo2
.pin DIN 3 ui0
.shift out=msb obits=16 in=msb ibits=16
.buffer tx rx
.reg R0 LOW-1
.reg R1 HIGH-1
.reg R3 1                               ; RX words to drop: the clock before the first frame
.reg R4 1

        WS.out=1
        WAIT !TXE, T=R0
        WAIT TICK, BCK.out=1, T=R1
        WAIT TICK, BCK.out=0, T=R0 -> last
bit:    WAIT TICK, DOUT.out=S, BCK.out=0, T=R0 -> last if OSRL
        WAIT TICK, BCK.out=1, SHX DIN, T=R1 -> bit
last:   DEC R4                          ; WS changes with the last bit of a channel
        ADD R2, #0 -> ws if Z
fetch:  -> quiet if !Z
        PULL -> miss if TXE
rise:   WAIT TICK, BCK.out=1, SHI DIN, T=R1
        ADD R3, #0
        -> drop if !Z
        PUSH -> bit if !RXF
        MOV R3, #FRAME-1 -> bit
drop:   DEC R3
        CLR ISR -> bit
ws:     WS.out=~, MOV R4, #SLOTW -> fetch
miss:   MOV R2, #FRAME
quiet:  DEC R2
        MOV OSR, #0 -> rise
