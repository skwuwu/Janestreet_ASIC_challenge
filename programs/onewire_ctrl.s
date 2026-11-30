; 1-Wire controller, standard speed (Maxim/Analog Devices AN126 timing).
; Open drain on DQ: out stays 0 and oe toggles.
; Host word: bit 0 = reset/presence, bits 8:1 = byte, sent LSB first.
;   reset -> RX word {presence}: 0 means a device answered.
;   byte  -> RX word {byte read back}. Write 0xFF to read a byte: a read slot
;            is a write-1 slot that also samples the line.
; Every slot is 70 us: 6 us low, sample at 15 us, release a 0 at 60 us,
; 10 us recovery. Reset: 480 us low, presence sampled 70 us after release,
; then 410 us before the next slot. US = clock cycles per microsecond.
.set US 60
.pin DQ 0 uio0
.shift out=lsb obits=9 in=lsb ibits=8
.reg R0 6*US-1          ; tA: initial low (write 1 / read)
.reg R1 9*US-1          ; release to sample: sample at 15 us
.reg R2 45*US-1         ; sample to end of a 0 at 60 us
.reg R3 10*US-1         ; recovery; also the 10 us reset time base

        DQ.out=0                            ; open drain: drive only through oe
cmd:    WAIT !TXE, PULL
        SHO -> reset if S                   ; bit 0: reset/presence
slot:   DQ.oe=1, T=R0                       ; slot start: pull low
        WAIT TICK, DQ.oe=~S, T=R1, SHO      ; 6 us: release for a 1
        WAIT TICK, SHI DQ, T=R2             ; 15 us: sample
        WAIT TICK, DQ.oe=0, T=R3            ; 60 us: release a 0
        WAIT TICK -> slot if !OSRE          ; 70 us: recovery done
        PUSH -> cmd

reset:  DQ.oe=1, T=R3, MOV R4, #48          ; pull low, 10 us ticks
rlow:   WAIT TICK, DEC R4
        -> rlow if !Z                       ; 480 us
        DQ.oe=0, MOV R4, #7                 ; release
rpres:  WAIT TICK, DEC R4
        -> rpres if !Z                      ; 70 us after release
        SHI DQ                              ; presence pulse: DQ low
        MOV R4, #41
rrec:   WAIT TICK, DEC R4
        -> rrec if !Z                       ; 410 us
        PUSH -> cmd
