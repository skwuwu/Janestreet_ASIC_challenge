; I2C controller (docs/arch/isa.md 12.5).
; Host word: bit 10 START before payload, bit 9 STOP only, bits 8:0 payload
; (write {data, 1}, read {0xFF, ack}). Each RX word is {bus data, ack bit}.
; R0 = half of tLOW - 1, R1 = tHIGH - 1 (defaults: 400 kHz).
.set T_LOW_HALF 39
.set T_HIGH 66
.pin SDA 0 uio0
.pin SCL 1 uio1
.shift out=msb obits=11 fill=1 in=msb ibits=9 autopush
.reg R0 T_LOW_HALF
.reg R1 T_HIGH

        SDA.out=0, SCL.out=0, T=R0          ; open-drain: out=0, oe=1 pulls low
cmd:    WAIT !TXE, PULL
        SHO -> start if S                   ; bit 10: START first
d2:     SHO -> stop if S                    ; bit 9: STOP only
bit:    WAIT TICK, SDA.oe=~S, SHO           ; mid-low: put bit on SDA (1 = release)
        WAIT TICK, SCL.oe=0                 ; end of low: release SCL
        WAIT SCL, T=R1                      ; clock stretching: wait for real high
        WAIT TICK, SCL.oe=1, T=R0, SHI SDA -> bit if !OSRE  ; end of high: sample, SCL low
        -> cmd
start:  WAIT TICK, SDA.oe=0
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1
        WAIT TICK, SDA.oe=1                 ; SDA falls while SCL high: START
        WAIT TICK, SCL.oe=1, T=R0 -> d2
stop:   WAIT TICK, SDA.oe=1
        WAIT TICK, SCL.oe=0
        WAIT SCL, T=R1
        WAIT TICK, SDA.oe=0 -> cmd          ; SDA rises while SCL high: STOP
