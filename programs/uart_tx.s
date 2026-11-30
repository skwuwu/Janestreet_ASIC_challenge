; UART TX 8N1 (docs/arch/isa.md 12.1). R0 = cycles per bit - 1.
.set BIT_DIV 520
.pin TX 0 uo0
.shift out=lsb obits=8
.reg R0 BIT_DIV

        TX.out=1, TX.oe=1, T=R0             ; idle high
idle:   WAIT !TXE, PULL, TX.out=0, T=R0     ; start bit, restart bit timer
bit:    WAIT TICK, TX.out=S, SHO -> bit if !OSRL
        WAIT TICK, TX.out=1                 ; stop bit
        WAIT TICK -> idle
