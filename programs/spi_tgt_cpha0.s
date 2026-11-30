; SPI target, CPHA=0, any CPOL (docs/arch/isa.md 12.4).
.pin SCK 0 ui0
.pin MOSI 1 ui1
.pin CS 2 ui2
.pin MISO 3 uio0
.shift out=msb obits=8 autopull in=msb ibits=8 autopush
.trap rise(CS) -> idle

idle:   MISO.oe=0, TRAP on                  ; released; CS rise anywhere lands here
        CLR ISR                             ; drop a partial word from an aborted frame
        WAIT !CS, MISO.oe=1, MISO.out=S     ; selected: first bit before leading edge
lead:   WAIT edge(SCK), SHX MOSI            ; leading edge: sample MOSI, retire the MISO bit
        WAIT edge(SCK), MISO.out=S -> lead  ; trailing edge: present the next bit
