; SPI controller, CPHA=0 (modes 0 and 2) (docs/arch/isa.md 12.3).
; R0 = half SCK period - 1. CPOL selects the SCK idle level.
.set CPOL 0
.set HALF_DIV 3
.pin SCK 0 uo0
.pin MOSI 1 uo1
.pin CS 2 uo2
.pin MISO 3 ui0
.shift out=msb obits=8 autopull in=msb ibits=8 autopush
.reg R0 HALF_DIV

        SCK.out=CPOL, CS.out=1, T=R0
idle:   WAIT !OSRE, CS.out=0, T=R0          ; byte available: select, restart phase
        MOSI.out=S, SHO                     ; first bit before the leading edge
lead:   WAIT TICK, SCK.out=~, SHI MISO      ; leading edge: sample
        WAIT TICK, SCK.out=~, MOSI.out=S, SHO -> lead if !OSRE  ; trailing: next bit
        WAIT TICK, CS.out=1 -> idle         ; CS hold, deselect
