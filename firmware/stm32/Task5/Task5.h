#ifndef TASK5_H
#define TASK5_H

/* Interface to the competition selector. Only Task5.c owns the route state. */
typedef enum
{
	TASK5_RUNNING,
	TASK5_DONE,
	TASK5_ERROR
} Task5Result_t;

#define T5_POST_REAR_TICKS  0U   /* Fixed at the rear stop line. No menu adjustment. */

void Task5_Start(void);
Task5Result_t Task5_Tick10ms(void);
void Task5_Abort(void);
void Task5_PrintMode(void);

#endif
