; SPI target, CPHA=1, any CPOL (docs/arch/isa.md 12.4).
.pin SCK 0 ui0
.pin MOSI 1 ui1
.pin CS 2 ui2
.pin MISO 3 uio0
.shift out=msb obits=8 autopull in=msb ibits=8 autopush
.trap rise(CS) -> idle

idle:   MISO.oe=0, TRAP on
        CLR ISR
        WAIT !CS, MISO.oe=1
lead:   WAIT edge(SCK), MISO.out=S, SHO     ; leading edge: shift out
        WAIT edge(SCK), SHI MOSI -> lead    ; trailing edge: sample
