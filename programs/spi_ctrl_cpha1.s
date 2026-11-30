; SPI controller, CPHA=1 (modes 1 and 3) (docs/arch/isa.md 12.3).
.set CPOL 0
.set HALF_DIV 3
.pin SCK 0 uo0
.pin MOSI 1 uo1
.pin CS 2 uo2
.pin MISO 3 ui0
.shift out=msb obits=8 autopull in=msb ibits=8 autopush
.reg R0 HALF_DIV

        SCK.out=CPOL, CS.out=1, T=R0
idle:   WAIT !OSRE, CS.out=0, T=R0
lead:   WAIT TICK, SCK.out=~, MOSI.out=S, SHO   ; leading edge: shift out
        WAIT TICK, SCK.out=~, SHI MISO -> lead if !OSRE  ; trailing: sample
        WAIT TICK, CS.out=1 -> idle
