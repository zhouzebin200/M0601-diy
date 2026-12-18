.syntax unified
.cpu cortex-m0
.thumb
/* Only the non-position 0x64 reply reaches 25d4. The original routine
 * saves LR at entry and has already copied its low byte to the packet. */
.section .feedback,"ax"
bl speed_reply
.section .text.reply,"ax"
.thumb_func
speed_reply:
    ldrb r1,[r5,#1]
    cmp r1,#2
    bne normal
    ldrb r1,[r5,#18] /* offset 8 in the validated command after TX buffer */
    cmp r1,#0xd6
    bne normal
    ldrh r1,[r6,#30] /* filtered Q5, before integer conversion */
    strb r1,[r5,#5]
    lsrs r1,r1,#8
    strb r1,[r5,#4]
    lsrs r1,r0,#9
    adds r1,#128    /* bit 15 of 15-bit position flags Q5 feedback */
    strb r1,[r5,#6]
    bx lr
normal:
    lsrs r1,r0,#9
    strb r1,[r5,#6]
    bx lr
