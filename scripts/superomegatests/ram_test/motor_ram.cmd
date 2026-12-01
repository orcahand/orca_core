/* C28x addresses are 16-bit words. D4/D5 use CPU2's local address view. */
MEMORY
{
#if defined(CPU1)
    ENTRY : origin = 0x00a000, length = 0x000002
    CODE  : origin = 0x00a002, length = 0x005ffe /* LS4..7, D0..1 */
    DATA  : origin = 0x008000, length = 0x002000 /* LS0..3 */
    DMA   : origin = 0x010000, length = 0x002000 /* GS0 */
#else
    ENTRY : origin = 0x000000, length = 0x000002 /* ROM boot to M0 */
    CODE  : origin = 0x00c000, length = 0x004000 /* D4..5 */
    DATA  : origin = 0x016000, length = 0x003000 /* GS3 and lower GS4 */
    DMA   : origin = 0x019000, length = 0x001000 /* upper GS4 */
#endif
    STACK : origin = 0x000400, length = 0x0003f8 /* private M1 */
    C1MSG : origin = 0x03a000, length = 0x000400
    C2MSG : origin = 0x03b000, length = 0x000400
}

SECTIONS
{
    codestart : > ENTRY
    .text : > CODE, ALIGN(8)
    .TI.ramfunc : > DATA, ALIGN(8)
    .cinit : > DATA, ALIGN(8)
    .const : > DATA, ALIGN(8)
    .switch : > DATA
    .init_array : > DATA
    .stack : > STACK
    .bss : > DATA
    .data : > DATA
    .sysmem : > DATA
    DMA_TX_SECTION : > DMA
    MSGRAM_CPU1_TO_CPU2 : > C1MSG, type=NOINIT
    MSGRAM_CPU2_TO_CPU1 : > C2MSG, type=NOINIT
#if defined(CPU1)
    hal_data : > DATA, LOAD_START(loadStart_hal_data), LOAD_SIZE(loadSize_hal_data)
    user_data : > DATA, LOAD_START(loadStart_user_data), LOAD_SIZE(loadSize_user_data)
    foc_data : > DATA, LOAD_START(loadStart_foc_data), LOAD_SIZE(loadSize_foc_data)
    sys_data : > DATA, LOAD_START(loadStart_sys_data), LOAD_SIZE(loadSize_sys_data)
    dmaBuf_data : > DMA, LOAD_START(loadStart_dmaBuf_data), LOAD_SIZE(loadSize_dmaBuf_data)
    datalog_data : > DATA, LOAD_START(loadStart_datalog_data), LOAD_SIZE(loadSize_datalog_data)
    SFRA_F32_Data : > DATA, LOAD_START(loadStart_SFRA_F32_Data), LOAD_SIZE(loadSize_SFRA_F32_Data)
#else
    hal_data2 : > DATA, LOAD_START(loadStart_hal_data2), LOAD_SIZE(loadSize_hal_data2)
    user_data2 : > DATA, LOAD_START(loadStart_user_data2), LOAD_SIZE(loadSize_user_data2)
    foc_data2 : > DATA, LOAD_START(loadStart_foc_data2), LOAD_SIZE(loadSize_foc_data2)
    sys_data2 : > DATA, LOAD_START(loadStart_sys_data2), LOAD_SIZE(loadSize_sys_data2)
    dmaBuf_data2 : > DMA, LOAD_START(loadStart_dmaBuf_data2), LOAD_SIZE(loadSize_dmaBuf_data2)
    datalog_data2 : > DATA, LOAD_START(loadStart_datalog_data2), LOAD_SIZE(loadSize_datalog_data2)
    SFRA_F32_data2 : > DATA, LOAD_START(loadStart_SFRA_F32_Data2), LOAD_SIZE(loadSize_SFRA_F32_Data2)
#endif
}
