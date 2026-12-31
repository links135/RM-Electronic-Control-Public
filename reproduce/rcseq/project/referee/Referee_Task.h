#ifndef __REFEREE_TASK_H
#define __REFEREE_TASK_H

#define REFEREE_FIFO_BUF_LENGTH 1024

extern void Referee_Task(void const * argument);
extern void referee_unpack_fifo_data(void);

#endif
