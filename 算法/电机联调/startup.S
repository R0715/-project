.syntax unified
.cpu cortex-m3
.thumb

.section .isr_vector, "a", %progbits
.align 8
.word _stack_top
.word Reset_Handler
.rept 13
.word Default_Handler
.endr
.word SysTick_Handler
.rept 43
.word Default_Handler
.endr

.section .text.Reset_Handler, "ax", %progbits
.global Reset_Handler
.thumb_func
Reset_Handler:
    ldr r0, =0xe000ed08
    ldr r1, =0x08000000
    str r1, [r0]
    dsb
    isb
    ldr r0, =_data_load
    ldr r1, =_data_start
    ldr r2, =_data_end
.Lcopy:
    cmp r1, r2
    bhs .Lbss
    ldr r3, [r0], #4
    str r3, [r1], #4
    b .Lcopy
.Lbss:
    ldr r1, =_bss_start
    ldr r2, =_bss_end
    movs r3, #0
.Lzero:
    cmp r1, r2
    bhs .Lmain
    str r3, [r1], #4
    b .Lzero
.Lmain:
    bl main
    b Default_Handler

.section .text.Default_Handler, "ax", %progbits
.global Default_Handler
.thumb_func
Default_Handler:
    cpsid i
    /* SYSRESETREQ resets PWM peripherals and GPIO even when the bus fault was from an ISR. */
    ldr r0, =0xe000ed0c
    ldr r1, =0x05fa0004
    dsb
    str r1, [r0]
    dsb
.Lwait:
    b .Lwait
