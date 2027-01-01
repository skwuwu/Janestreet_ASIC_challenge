; SENT receiver (SAE J2716): one sensor, fast channel. PAUSE 1: the sensor sends a pause
; pulse after the CRC (it can look like a calibration pulse, so this must be set right).
;
; Signal on ui0. The tick length is measured on every calibration pulse (56 ticks), so a
; sensor clock off by up to 25 % is followed. TICK = nominal tick in cycles, 180 to 5400
; (3 to 90 us).
; RX words of a frame: status nibble, DATA data nibbles, CRC nibble, then a result and
; the measured tick length in cycles:
;   0xFFFF  CRC good (J2716 recommended CRC4: seed 5, a zero nibble at the end)
;   0xFFFE  CRC wrong
;   0xFFFD  a pulse that is no nibble; the nibbles before it belong to the broken frame
; 0xFFFC alone: no frame for TIMEOUT (100 ms). The status nibble is not in the CRC.
; The host compares successive tick lengths (1/64) and collects the slow channel.
.set TICK 180
.set DATA 6
.set PAUSE 0
.set TIMEOUT 6000000
.pin SIG 0 ui0 filter=4
.shift out=msb obits=4 in=msb ibits=16
.crc width=4 poly=0xD residue=0 src=out
.lut C0 TICK fall(SIG) 0b1110
.lut C1 TICK SIG 0b1101                 ; TICK or low
.buffer rx
.timeout TIMEOUT
.trap TMO -> lost
.reg R0 56-1
.reg R5 TICK*3//4

        TRAP on
first:  WAIT fall(SIG), KICK
sync:   T=R0, MOV R3, R5                ; cycles / 56 = tick length
        T=half, CLR R1
        TRAP on
s0:     WAIT TICK, ADD R1, #1           ; the low part, then levels: a fall is never missed
        DEC R3
        -> s0 if !SIG
s1:     WAIT C1 -> sync if !SIG         ; shorter than 3/4: no calibration pulse
        ADD R1, #1
        DEC R3
        -> s1 if !Z
        MOV R3, R5
s2:     WAIT C1 -> head if !SIG
        ADD R1, #1
        DEC R3
        -> s2 if !Z
        WAIT fall(SIG) -> sync          ; longer than 3/2: a pause

head:   DEC R1
        T=R1, CLR R2
        T=half, ADD R2, #-12            ; a nibble n is 12 + n ticks long
        ACC clr
        ACC on
        MOV OSR, #5                     ; seed
        SHO
        SHO
        SHO
        SHO
        ACC off
        MOV R4, #DATA+2
nib:    WAIT C0 -> edge if fall(SIG)
        ADD R2, #1 -> nib
edge:   T=half, MOV R3, R2
        AND R3, #15
        XOR R3, R2
        MOV ISR, R2 -> bad if !Z
        PUSH
        MOV OSR, R2
        SHO
        SHO
        SHO
        SHO
        ACC on                          ; from the first data nibble on
        CLR R2
        ADD R2, #-12
        DEC R4
        -> nib if !Z
        KICK -> good if CRCM
        ADD ISR, #-1
good:   ADD ISR, #-1
        MOV R4, #PAUSE
res:    PUSH
        ADD R1, #1
        MOV ISR, R1
        PUSH
        ADD R4, #0
skip:   DEC R4 -> sync if Z             ; R4 pulses to skip
        WAIT fall(SIG) -> skip
bad:    CLR ISR
        ADD ISR, #-3
        XOR R4, #DATA+2                 ; a bad first nibble: the pause was taken for the
        MOV R4, #PAUSE*(DATA+3) -> res if Z     ; calibration pulse, so the next one is known
        MOV R4, #0 -> res
lost:   CLR ISR
        ADD ISR, #-4
        PUSH -> first
