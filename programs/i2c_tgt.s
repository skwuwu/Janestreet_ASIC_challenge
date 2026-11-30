; I2C target (docs/arch/isa.md 12.6).
; RX words: address byte {addr, R/W} after a match, then written data bytes.
; R0 = own address << 1, R1 = data setup delay before releasing SCL.
.set ADDR 0x42
.set T_SETUP 15
.pin SDA 0 uio0 filter=4
.pin SCL 1 uio1 filter=2
.lut C0 edge(SDA) SCL 0b1000
.trap C0 -> evt
.shift in=msb ibits=8 out=msb obits=8 fill=1
.reg R0 ADDR << 1
.reg R1 T_SETUP

        SDA.out=0, SCL.out=0, TRAP on
idle:   WAIT FALSE                          ; park; only a bus event leaves
evt:    SDA.oe=0, SCL.oe=0, TRAP on -> idle if SDA  ; SDA high now: it was a STOP
        CLR ISR                             ; START: receive address byte
abit:   WAIT rise(SCL), SHI SDA -> abit if !ISRL
        MATCH R0, #0xFE                     ; Z = address match (R/W bit masked)
        WAIT fall(SCL) -> idle if !Z        ; not addressed: wait for next START
        SDA.oe=1, PUSH -> rd if I           ; ACK; report address+R/W; R/W=1: read
wr:     WAIT fall(SCL), SDA.oe=0            ; end of ACK clock: release SDA
wbit:   WAIT rise(SCL), SHI SDA -> wbit if !ISRL
        WAIT fall(SCL), SDA.oe=1, PUSH -> wr    ; ACK the byte, hand it to the host
rd:     WAIT fall(SCL), SCL.oe=1, SDA.oe=0  ; end of ACK clock: stretch SCL
rdat:   WAIT !TXE, PULL                     ; stretch until the host supplies data
        SDA.oe=~S, SHO, T=R1                ; first bit
        WAIT TICK, SCL.oe=0                 ; after data setup time, release SCL
rbit:   WAIT fall(SCL), SDA.oe=~S, SHO -> rbit if !OSRE ; after bit 8, S=fill releases SDA
        WAIT rise(SCL) -> idle if SDA       ; controller NACK: done, wait for STOP
        WAIT fall(SCL), SCL.oe=1 -> rdat    ; controller ACK: next byte
