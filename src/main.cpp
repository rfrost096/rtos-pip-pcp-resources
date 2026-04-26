#include "scheduler.h"
#include <Arduino.h>

TaskHandle_t xHandle1 = NULL;
TaskHandle_t xHandle2 = NULL;
TaskHandle_t xHandle3 = NULL;
TaskHandle_t xHandle4 = NULL;

static void testFunc(void *pvParameters) {
  TickType_t xMaxExecTime = *(TickType_t *)pvParameters;
  uint32_t start = micros();
  uint32_t wait_micros = (uint32_t)xMaxExecTime * (1000000UL / configTICK_RATE_HZ);
  while ((micros() - start) < wait_micros) {
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ; // wait for serial port to connect. Needed for native USB, on LEONARDO,
      // MICRO, YUN, and other 32u4 based boards.
  }

  /* vSchedulerInit only runs prvInitTCBArray if schedUSE_TCB_ARRAy is set */
  vSchedulerInit();

  static TickType_t wcet1 = pdMS_TO_TICKS(100);
  static TickType_t wcet2 = pdMS_TO_TICKS(150);
  static TickType_t wcet3 = pdMS_TO_TICKS(200);
  static TickType_t wcet4 = pdMS_TO_TICKS(150);

  vSchedulerPeriodicTaskCreate(testFunc, "t1", configMINIMAL_STACK_SIZE, &wcet1,
                               1, &xHandle1, pdMS_TO_TICKS(0),
                               pdMS_TO_TICKS(400), wcet1,
                               pdMS_TO_TICKS(400));
  vSchedulerPeriodicTaskCreate(testFunc, "t2", configMINIMAL_STACK_SIZE, &wcet2,
                               2, &xHandle2, pdMS_TO_TICKS(0),
                               pdMS_TO_TICKS(200), wcet2,
                               pdMS_TO_TICKS(500));
  vSchedulerPeriodicTaskCreate(testFunc, "t3", configMINIMAL_STACK_SIZE, &wcet3,
                               3, &xHandle3, pdMS_TO_TICKS(0),
                               pdMS_TO_TICKS(700), wcet3,
                               pdMS_TO_TICKS(800));
  vSchedulerPeriodicTaskCreate(testFunc, "t4", configMINIMAL_STACK_SIZE, &wcet4,
                               4, &xHandle4, pdMS_TO_TICKS(0),
                               pdMS_TO_TICKS(1000), wcet4,
                               pdMS_TO_TICKS(1000));

  vSchedulerStart();
}

void loop() {}
