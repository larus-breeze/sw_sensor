#ifndef INC_SYSTEM_SUPPORT_H_
#define INC_SYSTEM_SUPPORT_H_

uint64_t getTime_usec_privileged(void);
uint64_t getTime_usec_from_ISR(void); // for interrupts that may preempt or delay the SysTick
uint64_t getTime_usec(void);

#endif /* INC_SYSTEM_SUPPORT_H_ */
