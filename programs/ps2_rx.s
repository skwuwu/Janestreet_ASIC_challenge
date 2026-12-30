; PS/2 receiver (keyboard or mouse to host). The device drives both lines;
; DAT is valid at the falling edge of CLK (10 to 16.7 kHz).
; RX word: {stop, odd parity, data[7:0], start} in bits 10:0. The host checks
; parity and that start = 0 and stop = 1.
; If CLK stops inside a frame for TIMEOUT cycles, the partial frame is dropped,
; so a lost clock edge cannot misalign every later byte.
.set TIMEOUT 12000                      ; 200 us: two of the slowest clock periods
.pin CLK 0 uio0 filter=8
.pin DAT 1 uio1
.shift in=lsb ibits=11 autopush
.trap TICK -> drop
.reg R0 TIMEOUT-1

drop:   TRAP on, T=stop
        CLR ISR                         ; discard a partial frame
bit:    WAIT fall(CLK), SHI DAT, T=R0 -> bit if !ISRL   ; restart the timeout
        T=stop -> bit                   ; frame complete: no timeout while idle
