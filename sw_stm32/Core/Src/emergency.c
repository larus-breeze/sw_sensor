/** *****************************************************************************
 * @file    	emergency.c
 * @brief   	Error handling routines
 * @author  	Dr. Klaus Schaefer
 * @copyright 	Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * @license 	This project is released under the GNU Public License GPL-3.0

    <Larus Flight Sensor Firmware>

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.

 **************************************************************************/

#include <stdint.h>
#include "my_assert.h"
#include "stm32f407xx.h"
#include "emergency.h"
#include "embedded_memory.h"
#include "FreeRTOS.h"
#include "task.h"

void sync_logger(void );

COMMON register_dump_t register_dump;
COMMON uint32_t FPU_register_dump[32];
COMMON backtrace_t backtrace_dump;

#define CODE_START		0x08000000u
#define BACKTRACE_MAX_SCAN_WORDS	1024 // 4 KB of stack at most

extern uint8_t __code_end__[]; // linker script: end of all program code

//! end of the RAM block holding the address, 0 if it is in none
static uint32_t ram_block_end( uint32_t address)
{
  if( (address >= 0x20000000u) && (address < 0x20020000u)) // RAM 128 KB
    return 0x20020000u;
  if( (address >= 0x10000000u) && (address < 0x10010000u)) // CCM 64 KB
    return 0x10010000u;
  return 0;
}

//! true if value is a Thumb return address: odd, inside the code and right
//! behind a BL (32 bit) or BLX Rm (16 bit) instruction
static int is_return_address( uint32_t value)
{
  if( (value & 1u) == 0)
    return 0;
  uint32_t address = value & ~1u;
  if( (address < CODE_START + 4) || (address > (uint32_t)__code_end__))
    return 0;
  uint16_t first  = *(const uint16_t *)(address - 4);
  uint16_t second = *(const uint16_t *)(address - 2);
  if( ((first & 0xf800u) == 0xf000u) && ((second & 0xd000u) == 0xd000u)) // BL
    return 1;
  if( (second & 0xff87u) == 0x4780u) // BLX Rm
    return 1;
  return 0;
}

// freertos_tasks_c_additions.h, compiled into tasks.c
void vTaskGetStackRange( TaskHandle_t xTask, uint32_t * pulLow, uint32_t * pulHigh);

extern uint32_t _estack[]; // linker script: top of the main stack (MSP, in CCM)

//! End of the stack holding the address: the stack of the running task, the
//! main stack (exceptions, interrupts) or - if neither - the RAM block.
//! 0 if the address is in no RAM at all. Scanning beyond the own stack would
//! pick up stale return addresses from the stacks of other tasks.
static uint32_t stack_end( uint32_t address)
{
  uint32_t block_end = ram_block_end( address);
  if( block_end == 0)
    return 0;

  extern void * pxCurrentTCB;
  uint32_t tcb = (uint32_t)pxCurrentTCB;
  // the TCB pointer itself may be damaged in a crash: check before using it
  if( (tcb != 0) && ((tcb & 3u) == 0) && (ram_block_end( tcb) != 0))
    {
      uint32_t low, high;
      vTaskGetStackRange( (TaskHandle_t)pxCurrentTCB, &low, &high);
      if( (address >= low) && (address < high) && (high <= block_end))
	return high;
    }

  if( (address >= 0x10000000u) && (address < (uint32_t)_estack))
    return (uint32_t)_estack;

  return block_end;
}

void record_backtrace( const uint32_t * stack_pointer)
{
  backtrace_dump.count = 0;
  uint32_t address = (uint32_t)stack_pointer;
  if( address & 3u)
    return;
  uint32_t end = stack_end( address);
  if( end == 0)
    return; // corrupt stack pointer: nothing to trace

  for( unsigned i = 0;
      (i < BACKTRACE_MAX_SCAN_WORDS) && (address < end) && (backtrace_dump.count < BACKTRACE_DEPTH);
      ++i, address += 4)
    {
      uint32_t value = *(const uint32_t *)address;
      if( is_return_address( value))
	backtrace_dump.address[backtrace_dump.count++] = value;
    }
}

__attribute__((noinline)) void record_backtrace_here( void)
{
  const uint32_t * stack_pointer;
  __asm volatile ( "mov %0, sp" : "=r" (stack_pointer));
  record_backtrace( stack_pointer);
}

void record_interrupted_task( void)
{
  const uint32_t * frame = (const uint32_t *)__get_PSP(); // exception frame of the interrupted task
  uint32_t address = (uint32_t)frame;
  uint32_t end = ram_block_end( address);
  if( (end == 0) || (address & 3u) || (address + 8 * sizeof(uint32_t) > end))
    {
      backtrace_dump.count = 0;
      return;
    }

  register_dump.stacked_r0  = frame[0];
  register_dump.stacked_r1  = frame[1];
  register_dump.stacked_r2  = frame[2];
  register_dump.stacked_r3  = frame[3];
  register_dump.stacked_r12 = frame[4];
  register_dump.stacked_lr  = frame[5];
  register_dump.stacked_pc  = frame[6];
  register_dump.stacked_psr = frame[7];

  record_backtrace( frame + 8);
}

/**
 * @brief  This function handles exceptions triggered by bad parameters to lib functions
 */
void assert_failed( char * file, uint32_t line)
{
  emergency_write_crashdump( file, line);
  while(1)
    vTaskSuspend( NULL);
}

extern void finish_crash_handling(void);

void analyze_fault_stack(volatile unsigned int * hardfault_args)
{
  register_dump.stacked_r0 = ((unsigned long) hardfault_args[0]);
  register_dump.stacked_r1 = ((unsigned long) hardfault_args[1]);
  register_dump.stacked_r2 = ((unsigned long) hardfault_args[2]);
  register_dump.stacked_r3 = ((unsigned long) hardfault_args[3]);

  register_dump.stacked_r12 = ((unsigned long) hardfault_args[4]);
  register_dump.stacked_lr  = ((unsigned long) hardfault_args[5]);
  register_dump.stacked_pc  = ((unsigned long) hardfault_args[6]);
  register_dump.stacked_psr = ((unsigned long) hardfault_args[7]);

  register_dump.Hard_Fault_Status = *(uint32_t *) 0xe000ed2c;
  register_dump.IPSR = __get_IPSR();
  register_dump.Bad_Memory_Address = *(int*) 0xe000ed34;
  register_dump.Memory_Fault_status    = *(uint8_t*) 0xe000ed28;
  register_dump.Bus_Fault_Address=*(uint32_t *)0xe000ed38;
  register_dump.Bus_Fault_Status =*(uint8_t *) 0xe000ed29;
  register_dump.Usage_Fault_Status_Register = * (uint16_t *)0xe000ed2a;

  extern void * pxCurrentTCB;
  register_dump.active_TCB = pxCurrentTCB;

  record_backtrace( (const uint32_t *)hardfault_args + 8); // the caller frames above the exception frame

  finish_crash_handling();
}

// FPSCR cumulative exception flags
#define FPSCR_IOC 0x01 // invalid operation (NaN)
#define FPSCR_DZC 0x02 // division by zero
#define FPSCR_OFC 0x04 // overflow
#define FPSCR_UFC 0x08 // underflow (result denormal / flushed to zero)
#define FPSCR_IXC 0x10 // inexact
#define FPSCR_IDC 0x80 // input denormal
#define FPSCR_FATAL_FLAGS     ( FPSCR_IOC | FPSCR_DZC | FPSCR_OFC)
#define FPSCR_EXCEPTION_FLAGS ( FPSCR_FATAL_FLAGS | FPSCR_UFC | FPSCR_IXC | FPSCR_IDC)

/**
 * @brief  Inspect and clear the FPU exception flags of the interrupted context
 * @param  exc_return EXC_RETURN value (LR on FPU_IRQHandler entry)
 * @retval 1 if only benign flags (underflow, inexact, input denormal) were set
 *
 * The flags must be read from (and cleared in) the FPU context stacked for the
 * interrupted code, not from the live FPSCR: inside the handler FPSCR holds
 * FPDSCR's defaults, and on exception return the stacked FPSCR is restored -
 * leaving a flag set there re-triggers the FPU IRQ.
 */
uint32_t FPU_exception_is_benign( uint32_t exc_return)
{
  uint32_t fpscr;
  if( (exc_return & 0x10) == 0) // extended frame: interrupted code has an FPU context
    {
      __IO uint32_t * stacked_fpscr = (__IO uint32_t *)( FPU->FPCAR + 0x40);
      (void)__get_FPSCR(); // FPU access: forces pending lazy stacking, so the frame is valid
      fpscr = *stacked_fpscr;
      *stacked_fpscr = fpscr & ~FPSCR_EXCEPTION_FLAGS; // avoid triggering the FPU IRQ again
    }
  else
    {
      fpscr = __get_FPSCR();
      __set_FPSCR( fpscr & ~FPSCR_EXCEPTION_FLAGS);
    }

  if( fpscr & FPSCR_FATAL_FLAGS)
    {
      register_dump.FPU_StatusControlRegister = fpscr;
      return 0;
    }
  return 1;
}

/**
 * @brief  FPU exception interrupt
 *
 * Underflow, inexact and input-denormal are numerically harmless (e.g. tiny
 * variances in Kalman filters) and are just cleared.
 * Invalid operation, division by zero and overflow are fatal -> crash dump.
 */
__attribute__((naked)) void FPU_IRQHandler( void)
{
  __asm volatile
  (
      " push {r4, lr}                                                  \n"
      " mov r0, lr                                                     \n"
      " bl FPU_exception_is_benign                                     \n"
      " pop {r4, lr}                                                   \n"
      " cbz r0, 1f                                                     \n"
      " bx lr                                                          \n"
      "1:                                                              \n"
      " mov r5, #0                                                     \n"
      " tst lr, #4                                                     \n"
      " ite eq                                                         \n"
      " mrseq r0, msp                                                  \n"
      " mrsne r0, psp                                                  \n"
      " ldr r1, [r0, #24]                                              \n"
      " ldr r2, FPU_register_const	                               \n"
      "	vstmia r2, {s0-s31}		 			       \n"
      " ldr r2, handler1_address_const                                 \n"
      " bx r2                                                          \n"
      " .align 2                                                       \n"
      " handler1_address_const: .word analyze_fault_stack   	       \n"
      " FPU_register_const: .word FPU_register_dump       	       \n"
  );
}

/**
 * @brief   This function handles NMI exception.
 * @param  None
 * @retval None
 */
__attribute__((naked)) void
NMI_Handler(void)
{
  __asm volatile
  (
      " mov r5, #3                                                     \n"
      " tst lr, #4                                                     \n"
      " ite eq                                                         \n"
      " mrseq r0, msp                                                  \n"
      " mrsne r0, psp                                                  \n"
      " ldr r1, [r0, #24]                                              \n"
      " ldr r2, handler5u_address_const                                \n"
      " bx r2                                                          \n"
      " .align 2                                                       \n"
      " handler5u_address_const: .word analyze_fault_stack	       \n"
  );
}

/**
 * @brief  This function handles Hard Fault exception.
 * @param  None
 * @retval None
 */
__attribute__((naked)) void
HardFault_Handler(void)
{
  __asm volatile
  (
      " mov r5, #0                                              \n"
      " tst lr, #4                                              \n"
      " ite eq                                                  \n"
      " mrseq r0, msp                                           \n"
      " mrsne r0, psp                                           \n"
      " ldr r1, [r0, #24]                                       \n"
      " ldr r2, handler2_address_const                          \n"
      " bx r2                                                   \n"
      " .align 2                                                \n"
      " handler2_address_const: .word analyze_fault_stack	\n"
  );
}

/**
 * @brief  This function handles Memory Manage exception.
 * @param  None
 * @retval None
 */
__attribute__((naked)) void
MemManage_Handler(void)
{
  // Naked: no C code allowed here - MMFAR and MMFSR are captured in
  // analyze_fault_stack() into register_dump.Bad_Memory_Address and
  // register_dump.Memory_Fault_status.
  // If you are stranded here:
  // Check Bad_Memory_Address and Bad_Instruction_Address !
	  // 0x92 : Stack overflow (push)
	  // 0x82 : Data access error
	  // 0x81 : Instruction access error
	  // 0x10 : MPU fault while stacking

  __asm volatile
  (
      " mov r5, #0                                                     \n"
      " tst lr, #4                                                     \n"
      " ite eq                                                         \n"
      " mrseq r0, msp                                                  \n"
      " mrsne r0, psp                                                  \n"
      " ldr r1, [r0, #24]                                              \n"
      " ldr r2, handler3_address_const                                 \n"
      " bx r2                                                          \n"
      " .align 2                                                       \n"
      " handler3_address_const: .word analyze_fault_stack   	       \n"
  );
}

/**
 * @brief  This function handles Bus Fault exception.
 * @param  None
 * @retval None
 */
__attribute__((naked)) void
BusFault_Handler(void)
{
  // Naked: no C code allowed here - BFAR and BFSR are captured in
  // analyze_fault_stack() into register_dump.Bus_Fault_Address and
  // register_dump.Bus_Fault_Status.
	// bus fault status:
	// 0x92 stacking error address valid
	// 0x80 Bus_Fault_Address valid
	// 0x10 stacking error address INvalid
	// 0x08 un-stacking error
	// 0x04 imprecise error
	// 0x02 bus error during data access, size incorrect, disallowed in user mode ...
	// 0x01 branch to invalid memory, invalid EXC. return code, vector table error ...
  __asm volatile
  (
      " mov r5, #2                                                     \n"
      " tst lr, #4                                                     \n"
      " ite eq                                                         \n"
      " mrseq r0, msp                                                  \n"
      " mrsne r0, psp                                                  \n"
      " ldr r1, [r0, #24]                                              \n"
      " ldr r2, handler4_address_const                                 \n"
      " bx r2                                                          \n"
      " .align 2                                                       \n"
      " handler4_address_const: .word analyze_fault_stack  \n"
  );
}

/**
 * @brief  This function handles Usage Fault exception.
 * @param  None
 * @retval None
 */
__attribute__((naked)) void
UsageFault_Handler(void)
{
  // Naked: no C code allowed here - UFSR is captured in analyze_fault_stack()
  // into register_dump.Usage_Fault_Status_Register.
  __asm volatile
  (
      " mov r5, #3                                                     \n"
      " tst lr, #4                                                     \n"
      " ite eq                                                         \n"
      " mrseq r0, msp                                                  \n"
      " mrsne r0, psp                                                  \n"
      " ldr r1, [r0, #24]                                              \n"
      " ldr r2, handler3u_address_const                                \n"
      " bx r2                                                          \n"
      " .align 2                                                       \n"
      " handler3u_address_const: .word analyze_fault_stack	       \n"
  );
}

/**
 * @brief  This function handles Debug Monitor exception.
 * @param  None
 * @retval None
 */
void DebugMon_Handler(void)
{
}

/**
 * @brief  This function handles FreeRTOS's Stack Overflow exception.
 */
void
vApplicationStackOverflowHook(void)
{
  ASSERT(0);
}

/**
 * @brief  This function handles FreeRTOS's out of memory exception.
 */
void
vApplicationMallocFailedHook(void)
{
  ASSERT(0);
}

/**
 * @brief  This function handles FreeRTOS's out of memory exception.
 */
__attribute__((naked)) void
illegal_interrupt_vector_hook(void) // reached via "b" from Default_Handler: LR still holds EXC_RETURN
{
  __asm volatile
  (
      " mov r5, #3                                                     \n"
      " tst lr, #4                                                     \n"
      " ite eq                                                         \n"
      " mrseq r0, msp                                                  \n"
      " mrsne r0, psp                                                  \n"
      " ldr r1, [r0, #24]                                              \n"
      " ldr r2, handler4u_address_const                                \n"
      " bx r2                                                          \n"
      " .align 2                                                       \n"
      " handler4u_address_const: .word analyze_fault_stack	       \n"
  );
}

void vApplicationReturnFromTaskProcedureHook( void)
{
	ASSERT(0);
	vTaskSuspend( NULL);
}

void abort( void)
{
  while( 1)
    ASSERT( 0);
}

#define SHORTCUT( fkt_name) \
void fkt_name(void) { while(1) { ASSERT(0);} }

//SHORTCUT( _sbrk)
SHORTCUT( _read)
//SHORTCUT( _write)
SHORTCUT( __cxa_pure_virtual)
SHORTCUT( __wrap___aeabi_unwind_cpp_pr0)
