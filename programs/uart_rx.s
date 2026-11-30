; UART RX 8N1 (docs/arch/isa.md 12.2). R0 = cycles per bit - 1.
; Each pushed word is {stop bit, data[7:0]}; F0 flags a framing error.
.set BIT_DIV 520
.pin RX 0 ui0
.shift in=lsb ibits=9 autopush
.reg R0 BIT_DIV

        T=R0                                ; period register = R0
idle:   WAIT fall(RX), T=half               ; start edge: next TICK at mid start bit
        WAIT TICK -> idle if RX             ; high at mid start bit: glitch, ignore
bit:    WAIT TICK, SHI RX -> bit if !ISRL   ; 8 data bits + stop bit at bit centers
        -> idle if RX                       ; stop bit high: frame OK
        WAIT RX, FLAG set 0 -> idle         ; framing error or break: wait for idle line
