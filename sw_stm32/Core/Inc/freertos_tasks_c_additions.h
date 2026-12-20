/** *****************************************************************************
 * @file    	freertos_tasks_c_additions.h
 * @brief   	Larus additions compiled into FreeRTOS tasks.c
 *
 * Included at the end of tasks.c (configINCLUDE_FREERTOS_TASK_C_ADDITIONS_H,
 * FreeRTOSConfig.h), so the functions here can read the private TCB_t.
 **************************************************************************/

#ifndef FREERTOS_TASKS_C_ADDITIONS_H_
#define FREERTOS_TASKS_C_ADDITIONS_H_

#if ( configRECORD_STACK_HIGH_ADDRESS != 1 )
    #error "vTaskGetStackRange() needs configRECORD_STACK_HIGH_ADDRESS 1"
#endif

/*
 * Stack range of a task: *pulLow = lowest word, *pulHigh = one past the
 * highest word. Used by the crash back-trace (emergency.c) to scan only the
 * stack of the crashed task. The TCB is in the RTOS heap: privileged callers
 * only. Not PRIVILEGED_FUNCTION on purpose - privileged_functions is full.
 */
void vTaskGetStackRange( TaskHandle_t xTask, uint32_t * pulLow, uint32_t * pulHigh )
{
    const TCB_t * pxTCB = ( const TCB_t * ) xTask;

    *pulLow = ( uint32_t ) pxTCB->pxStack;
    *pulHigh = ( uint32_t ) ( pxTCB->pxEndOfStack + 1 );
}

#endif /* FREERTOS_TASKS_C_ADDITIONS_H_ */
