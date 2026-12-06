; ==============================================================================
; 8086 ASSEMBLY LANGUAGE PROGRAM (ALP) - ADAPTIVE UFLS CONTROLLER
; Course: 21ECC301P Microprocessor, Microcontroller, and Interfacing Techniques
; Authors: VISHVA J (RA2411004020107) & THARUN D (RA2411004020112)
; Hardware: Intel 8086 CPU interfaced with 8255 PPI and 8253 PIT
; ==============================================================================
.MODEL SMALL
.STACK 100H

.DATA
    ; Port Address Definitions for 8255 PPI
    PORT_A   EQU 0F0H   ; Port A: 8-bit Scaled Frequency Input (f - 40.0 Hz) * 10
    PORT_B   EQU 0F2H   ; Port B: 8-bit Signed ROCOF Input (df/dt * 100)
    PORT_C   EQU 0F4H   ; Port C: Relay Control Output (Bit 0=S1, Bit 1=S2, Bit 2=S3, Bit 3=CRIT)
    CTRL_REG EQU 0F6H   ; 8255 Control Register Address

    ; Threshold Definitions (Scaled Integer Units)
    TH_S1_FREQ DB 95    ; Stage 1 Freq: (49.50 - 40.0) * 10 = 95
    TH_S2_FREQ DB 90    ; Stage 2 Freq: (49.00 - 40.0) * 10 = 90
    TH_S3_FREQ DB 85    ; Stage 3 Freq: (48.50 - 40.0) * 10 = 85
    TH_RESTORE DB 98    ; Restore Freq: (49.80 - 40.0) * 10 = 98

    TH_S1_ROCOF DB -50  ; Stage 1 ROCOF: -0.50 * 100 = -50
    TH_S2_ROCOF DB -100 ; Stage 2 ROCOF: -1.00 * 100 = -100
    TH_S3_ROCOF DB -150 ; Stage 3 ROCOF: -1.50 * 100 = -150

    CURR_RELAY DB 0FH   ; Initial Relay State: 00001111B (All Feeders Online, Bit 3=CRIT)

.CODE
MAIN PROC
    MOV AX, @DATA
    MOV DS, ES

    ; Step 1: Initialize 8255 PPI Control Word
    ; Mode 0: Port A = Input (90H), Port B = Input (02H), Port C = Output (00H)
    ; Control Word = 10010010B = 92H
    MOV AL, 92H
    MOV DX, CTRL_REG
    OUT DX, AL          ; Program 8255 Control Register

    ; Step 2: Initialize Relay State (Energize All Feeders - Bit 3 CRIT permanently 1)
    MOV AL, 0FH         ; S1=1, S2=1, S3=1, CRIT=1
    MOV CURR_RELAY, AL
    MOV DX, PORT_C
    OUT DX, AL          ; Output initial state to Port C

MONITOR_LOOP:
    ; Step 3: Read Scaled Frequency from Port A
    MOV DX, PORT_A
    IN AL, DX           ; Read Frequency into AL
    MOV BL, AL          ; Store Frequency in BL

    ; Step 4: Read Signed ROCOF from Port B
    MOV DX, PORT_B
    IN AL, DX           ; Read ROCOF into AL
    MOV CL, AL          ; Store ROCOF in CL

    ; Step 5: Evaluate Stage 3 Emergency Condition (f <= 48.50 OR df/dt < -1.50)
    CMP BL, TH_S3_FREQ
    JBE TRIP_STAGE_3    ; If Frequency <= 48.50 Hz -> Trip Stage 3
    CMP CL, TH_S3_ROCOF
    JL TRIP_STAGE_3     ; If ROCOF < -1.50 Hz/s -> Trip Stage 3

    ; Step 6: Evaluate Stage 2 Condition (f <= 49.00 OR df/dt < -1.00)
    CMP BL, TH_S2_FREQ
    JBE TRIP_STAGE_2    ; If Frequency <= 49.00 Hz -> Trip Stage 2
    CMP CL, TH_S2_ROCOF
    JL TRIP_STAGE_2     ; If ROCOF < -1.00 Hz/s -> Trip Stage 2

    ; Step 7: Evaluate Stage 1 Condition (f <= 49.50 OR df/dt < -0.50)
    CMP BL, TH_S1_FREQ
    JBE TRIP_STAGE_1    ; If Frequency <= 49.50 Hz -> Trip Stage 1
    CMP CL, TH_S1_ROCOF
    JL TRIP_STAGE_1     ; If ROCOF < -0.50 Hz/s -> Trip Stage 1

    ; Step 8: Evaluate Restoration Condition (f >= 49.80 Hz AND ROCOF >= 0)
    CMP BL, TH_RESTORE
    JAE CHECK_RESTORE
    JMP OUTPUT_ACTUATION

TRIP_STAGE_3:
    AND CURR_RELAY, 08H ; Mask out Bits 0, 1, 2 (Keep Bit 3 CRIT = 1)
    JMP OUTPUT_ACTUATION

TRIP_STAGE_2:
    AND CURR_RELAY, 0CH ; Mask out Bits 0, 1 (S1=0, S2=0, S3=1, CRIT=1)
    JMP OUTPUT_ACTUATION

TRIP_STAGE_1:
    AND CURR_RELAY, 0EH ; Mask out Bit 0 (S1=0, S2=1, S3=1, CRIT=1)
    JMP OUTPUT_ACTUATION

CHECK_RESTORE:
    CMP CL, 0           ; Ensure df/dt >= 0 (Frequency no longer falling)
    JL OUTPUT_ACTUATION
    OR CURR_RELAY, 0FH  ; Restore all feeders: 00001111B

OUTPUT_ACTUATION:
    OR CURR_RELAY, 08H  ; HARD-LOCK: Enforce Bit 3 (CRITICAL) is ALWAYS 1
    MOV AL, CURR_RELAY
    MOV DX, PORT_C
    OUT DX, AL          ; Drive updated relay contact word to Port C

    CALL DELAY_10MS     ; Microprocessor pacing delay
    JMP MONITOR_LOOP    ; Repeat continuous monitoring loop

MAIN ENDP

DELAY_10MS PROC NEAR
    MOV CX, 2500
D_LOOP:
    NOP
    LOOP D_LOOP
    RET
DELAY_10MS ENDP

END MAIN
