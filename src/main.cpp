#include "FreeRTOSVariant.h"
#include "portmacro.h"
#include "scheduler.h"
#include <Arduino.h>

#define MULTIPLIER 10
#define ITERATIONS_PER_TICK 7297

TaskHandle_t xHandle1 = NULL;
TaskHandle_t xHandle2 = NULL;
TaskHandle_t xHandle3 = NULL;
TaskHandle_t xHandle4 = NULL;
TaskHandle_t xHandle5 = NULL;

// static TaskStatus_t
//     pxUserTaskStatusArray[schedMAX_NUMBER_OF_PERIODIC_TASKS + 5];

// static void getRuntime(uint32_t *ulTaskStartRunTime) {
//   uint32_t ulTotalRunTime;
//
//   UBaseType_t uxRealTaskCount = uxTaskGetSystemState(
//       pxUserTaskStatusArray, schedMAX_NUMBER_OF_PERIODIC_TASKS + 5,
//       &ulTotalRunTime);
//
//   for (UBaseType_t idx = 0; idx < uxRealTaskCount; idx++) {
//     if (pxUserTaskStatusArray[idx].xHandle == xTaskGetCurrentTaskHandle()) {
//       *ulTaskStartRunTime = pxUserTaskStatusArray[idx].ulRunTimeCounter;
//     }
//   }
// }

// 6155 tasks.c
// #if ( configGENERATE_RUN_TIME_STATS == 1 )
// {
//     pxTaskStatus->ulRunTimeCounter = pxTCB->ulRunTimeCounter;
// }

/* Get the current runtime of the current task on the
 * CPU. Uses ulRunTimeCounter that uses micros()
 * and is set using configGENERATE_RUN_TIME_STATS */
static void getRuntime(uint32_t *ulTaskRunTime) {
  TaskStatus_t xTaskDetails;
  vTaskGetInfo(NULL, &xTaskDetails, pdFALSE, eInvalid);
  *ulTaskRunTime = xTaskDetails.ulRunTimeCounter;
}

static void testFunc(void *pvParameters) {
  uint32_t ulTaskStartRunTime;

  getRuntime(&ulTaskStartRunTime);

  TickType_t xMaxExecTime = *(TickType_t *)pvParameters;

  // --> MODIFCIATION <--
  // I am adding a 2ms (2000us) buffer for loop overhead. for
  // 100ms-200ms WCET this is 1-2% buffer which i think is
  // reasonable for this simulation.
  // If I had infinite time, I would go through the effort of
  // testing the actual loop execution time to get even more
  // accurate WCET simulation
  uint32_t wait_micros =
      ((uint32_t)xMaxExecTime * (1000000UL / configTICK_RATE_HZ) - 2000);

  uint32_t ulTaskCurrRunTime = ulTaskStartRunTime;

  // overflow safe sanity check 8bit:
  // ulTaskStartRunTime is 255
  // ulTaskCurrRunTime = 4 (5ms after)
  // wait_micros = 16
  // 4 - 255 = -251 = 5 < 16 correct
  while ((ulTaskCurrRunTime - ulTaskStartRunTime) < wait_micros) {
    getRuntime(&ulTaskCurrRunTime);
  }
}

// static void tickToMicros(uint32_t *wait_micros, TickType_t xTickTime) {
//   *wait_micros = ((uint32_t)xTickTime * (1000000UL / configTICK_RATE_HZ));
// }

static void waitIterations(uint32_t xIterations) {
  for (volatile uint32_t i = 0; i < xIterations; i++) {
    __asm__ __volatile__("nop\n\t");
  }
}

int xR1Data = 0;
void *pxR1Handle = (void *)&xR1Data;
int xR2Data = 0;
void *pxR2Handle = (void *)&xR2Data;

uint32_t wait1[3] = {0};
uint32_t wait2[3] = {0};
uint32_t wait3[1] = {0};
uint32_t wait4[5] = {0};
uint32_t wait5[3] = {0};

static void taskOne(void *pvParameters) {
  waitIterations(wait1[0]);

  vSchedulerSemaphoreTake(pxR1Handle);

  waitIterations(wait1[1]);

  vSchedulerSemaphoreGive(pxR1Handle);

  waitIterations(wait1[2]);
}

static void taskTwo(void *pvParameters) {
  waitIterations(wait2[0]);

  vSchedulerSemaphoreTake(pxR2Handle);

  waitIterations(wait2[1]);

  vSchedulerSemaphoreGive(pxR2Handle);

  waitIterations(wait2[2]);
}

static void taskThree(void *pvParameters) { waitIterations(wait3[0]); }

static void taskFour(void *pvParameters) {

  waitIterations(wait4[0]);

  vSchedulerSemaphoreTake(pxR1Handle);

  waitIterations(wait4[1]);

  vSchedulerSemaphoreTake(pxR2Handle);

  waitIterations(wait4[2]);

  vSchedulerSemaphoreGive(pxR2Handle);

  waitIterations(wait4[3]);

  vSchedulerSemaphoreGive(pxR1Handle);

  waitIterations(wait4[4]);
}

static void taskFive(void *pvParameters) {
  waitIterations(wait5[0]);

  vSchedulerSemaphoreTake(pxR2Handle);

  waitIterations(wait5[1]);

  vSchedulerSemaphoreGive(pxR2Handle);

  waitIterations(wait5[2]);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ; // wait for serial port to connect. Needed for native USB, on LEONARDO,
      // MICRO, YUN, and other 32u4 based boards.
  } /* vSchedulerInit only runs prvInitTCBArray if schedUSE_TCB_ARRAy is set */

  vSchedulerInit();

  static TickType_t wcet1 = 3 * MULTIPLIER;
  wait1[0] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;
  wait1[1] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;
  wait1[2] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;

  static TickType_t wcet2 = 3 * MULTIPLIER;
  wait2[0] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;
  wait2[1] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;
  wait2[2] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;

  static TickType_t wcet3 = 2 * MULTIPLIER;
  // This should just be 2 but sometimes due to the splicing it gets
  // counted for more ticks than it actually takes up, so I'm making
  // it run just a little faster for demonstration purposes
  wait3[0] = ((uint32_t)19 * MULTIPLIER * ITERATIONS_PER_TICK) / 10;

  static TickType_t wcet4 = 6 * MULTIPLIER;
  wait4[0] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;
  wait4[1] = (((uint32_t)3 * MULTIPLIER * ITERATIONS_PER_TICK) / 2);
  wait4[2] = (((uint32_t)3 * MULTIPLIER * ITERATIONS_PER_TICK) / 2);
  wait4[3] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;
  wait4[4] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;

  static TickType_t wcet5 = 6 * MULTIPLIER;
  wait5[0] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;
  wait5[1] = (uint32_t)4 * MULTIPLIER * ITERATIONS_PER_TICK;
  wait5[2] = (uint32_t)1 * MULTIPLIER * ITERATIONS_PER_TICK;

  /* I'm choosing periods that will repeat at the quickest interval while
   * presevering the first 20 time units since that what we did
   * for the homework. Harmonic on 120. */

  vSchedulerPeriodicTaskCreate(taskOne, "t1", configMINIMAL_STACK_SIZE, &wcet1,
                               5, &xHandle1, 7 * MULTIPLIER, 24 * MULTIPLIER,
                               wcet1, 24 * MULTIPLIER);
  vSchedulerPeriodicTaskCreate(taskTwo, "t2", configMINIMAL_STACK_SIZE, &wcet2,
                               4, &xHandle2, 5 * MULTIPLIER, 30 * MULTIPLIER,
                               wcet2, 30 * MULTIPLIER);
  vSchedulerPeriodicTaskCreate(taskThree, "t3", configMINIMAL_STACK_SIZE,
                               &wcet3, 3, &xHandle3, 4 * MULTIPLIER,
                               40 * MULTIPLIER, wcet3, 800);
  vSchedulerPeriodicTaskCreate(taskFour, "t4", configMINIMAL_STACK_SIZE, &wcet4,
                               2, &xHandle4, 2 * MULTIPLIER, 60 * MULTIPLIER,
                               wcet4, 60 * MULTIPLIER);
  vSchedulerPeriodicTaskCreate(taskFive, "t5", configMINIMAL_STACK_SIZE, &wcet5,
                               1, &xHandle5, 0 * MULTIPLIER, 120 * MULTIPLIER,
                               wcet5, 120 * MULTIPLIER);

  static TaskHandle_t *pxR1Tasks[2] = {&xHandle1, &xHandle4};
  static TaskHandle_t *pxR2Tasks[3] = {&xHandle2, &xHandle4, &xHandle5};

  vSchedulerResourceRegister(pxR1Handle, pxR1Tasks, 2);
  vSchedulerResourceRegister(pxR2Handle, pxR2Tasks, 3);

  vSchedulerStart();
}

void loop() {}
