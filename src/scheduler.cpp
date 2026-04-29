#include "scheduler.h"
#include "Arduino_FreeRTOS.h"
#include "FreeRTOSVariant.h"
#include "portmacro.h"
#include "projdefs.h"
#include <avr/interrupt.h>

#if (schedDEBUG == 1)
#define schedDEBUG_HEALTH 1
#define schedDEBUG_RESOURCE 1
// Must be power of 2
#define schedEVENT_ARRAY_SIZE 128
#endif /* schedDEBUG */

/* Extended Task control block for managing periodic tasks within this library.
 */
typedef struct xExtended_TCB {

  // --- Original Task Code ---
  TaskFunction_t pvTaskCode; /* Function pointer to the code that will be run
                                periodically. */

  // --- xTaskCreate FIELDS ---
  // user-defined and remain constant
  const char *pcName;         /* Name of the task. */
  UBaseType_t uxStackDepth;   /* Stack size of the task. */
  void *pvParameters;         /* Parameters to the task function. */
  UBaseType_t uxPriority;     /* Priority of the task. */
  TaskHandle_t *pxTaskHandle; /* Task handle for the task. */

  // --- SCHEDULER FIELDS ---
  // user-defined and used in scheduling tasks
  TickType_t xReleaseTime;      /* "PHI" Release time of the task. */
  TickType_t xRelativeDeadline; /* "D" Relative deadline of the task. */
  TickType_t xPeriod;           /* "T" Task period. */
  TickType_t xMaxExecTime;      /* "C" Worst-case execution time of the task. */

  // --- TRACKING FIELDS ---
  TickType_t xLastWakeTime; /* Last time stamp when the task was running. */
  BaseType_t xExecutedOnce; /* pdTRUE if the task has executed once. */
  BaseType_t xInUse;        /* pdFALSE if this extended TCB is empty. */

#if (schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_RMS ||                   \
     schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_DMS)
  BaseType_t xPriorityIsSet; /* pdTRUE if the priority is assigned. */
#endif                       /* schedSCHEDULING_POLICY */

#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)
  TickType_t xAbsoluteDeadline; /* Absolute deadline of the task. */
  BaseType_t xWorkIsDone; /* pdFALSE if the job is not finished, pdTRUE if the
                             job is finished. */
#endif                    /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */

#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)
  TickType_t xExecTime;            /* Current execution time of the task. */
  TickType_t xAbsoluteUnblockTime; /* The task will be unblocked at this time if
                                      it is blocked by the scheduler task. */
  BaseType_t xSuspended;           /* pdTRUE if the task is suspended. */
  BaseType_t xMaxExecTimeExceeded; /* pdTRUE if execTime exceeds maxExecTime */
#endif /* schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */

#if (schedDEBUG_HEALTH == 1)
  BaseType_t xNumJobs;
#endif /* schedDEBUG_HEALTH */
} SchedTCB_t;

#if (schedRESOURCES == schedPIP || schedRESOURCES == schedPCP)

typedef struct xResource {
  // User provided variables
  void *pxResourceHandle;
  size_t xTaskCount;

  // Scheduler variables
  SemaphoreHandle_t xSemaphoreHandle;

  TaskHandle_t pxTaskHandle;

#if (schedRESOURCES == schedPIP)
  BaseType_t xCurrPrio;
#endif /* schedPCP */

#if (schedRESOURCES == schedPCP)
  BaseType_t xPrioCeil;
#endif /* schedPCP */

} Resource_t;

#define schedMAX_RESOURCES 5

static Resource_t xResourceArray[schedMAX_RESOURCES] = {{0}};
static TaskHandle_t *xResourceTaskArray[schedMAX_RESOURCES]
                                       [schedMAX_NUMBER_OF_PERIODIC_TASKS] = {
                                           {NULL}};
static void prvInitResourceArrays();
static BaseType_t prvFindEmptyResourceIdx(void);
static BaseType_t prvGetResourceIndexFromHandle(void *xResourceHandle);

#if (schedRESOURCES == schedPCP)
static void prvSetResourcePrioCeil();
#endif
#endif /* schedPIP */

#if (schedDEBUG == 1)
typedef enum EventType {
  SUSPEND,
  RESUME,
  RECREATE,
  SWITCH_IN,
  EVENT_BUFFER_OCCUPANCY,
  TOTAL_MICRO,
  TASK_MICRO,
  TASK_JOBS,
  TAKE_RESOURCE,
  GIVE_RESOURCE,
  BLOCKED_RESOURCE
} EventType_t;

typedef struct EventReport {
  uint8_t xSync : 4;      // Use extra space as a sync
  uint8_t xEventType : 4; // Split this since we only have 4 options
  uint8_t xTaskID;
  uint32_t xEventTick;
} EventReport_t;

volatile EventReport_t xEventReportArray[schedEVENT_ARRAY_SIZE] = {{0}};
volatile uint32_t xEventReportArrayIndex = 0;
volatile uint32_t xEventReportReadIndex = 0;

static TaskHandle_t xSerialHandle = NULL;
static BaseType_t xSerialJobs = 0;

static TaskStatus_t pxTaskStatusArray[schedMAX_NUMBER_OF_PERIODIC_TASKS + 5];
#endif /* schedDEBUG */

static TickType_t xSystemStartTime = 0;
static SchedTCB_t xTCBArray[schedMAX_NUMBER_OF_PERIODIC_TASKS] = {{0}};
static BaseType_t xTaskCounter = 0;

static void prvInitTCBArray(void); // ==== ARRAY FUNCTIONS ====
static BaseType_t prvFindEmptyElementIndexTCB(void);
static void prvDeleteTCBFromArray(BaseType_t xIndex);
static BaseType_t prvGetTCBIndexFromHandle(TaskHandle_t xTaskHandle);

static void prvPeriodicTaskCode(void *pvParameters); // SCHEDULE FUNCTIONS
static void prvCreateAllTasks(void);

#if (schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_RMS ||                   \
     schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_DMS)
static void prvSetFixedPriorities(void);
#endif /* schedSCHEDULING_POLICY_RMS */

#if (schedUSE_SCHEDULER_TASK == 1) // TODO

// FreeRTOSConfig.h requirements for vApplicationTickHook to work
#if (configUSE_TICK_HOOK && INCLUDE_xTaskGetIdleTaskHandle &&                  \
     INCLUDE_xTaskGetCurrentTaskHandle)

// void vApplicationTickHook(void);

#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1 ||                          \
     schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)

// ========== vApplicationTickHook FUNCTION CALLS ===========
#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)
static void prvExecTimeExceedHook(TickType_t xTickCount,
                                  SchedTCB_t *pxCurrentTask);
#endif /* schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */
static void prvWakeScheduler(void);

// =========== SCHEDULER FUNCTION CALLS =============
// Only wakes up from the two functions above
static void prvCreateSchedulerTask(void);
static void prvSchedulerFunction(void *pvParameters);
#if (schedDEBUG == 1)
void prvSerialTask(void *pvParameters);
static void prvWriteEvent(EventReport_t xEventReport);
static uint8_t prvGetTaskID(TaskHandle_t pxTaskHandle);
#endif /* schedDEBUG */

static void prvSchedulerCheckTimingError(TickType_t xTickCount,
                                         SchedTCB_t *pxTCB);
static TickType_t xSchedulerWakeCounter = 0;
static TaskHandle_t xSchedulerHandle = NULL;
static BaseType_t xSchedulerJobs = 0;

// ========== prvSchedulerFunction FUNCTION CALLS ===========
#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)
static void prvCheckDeadline(SchedTCB_t *pxTCB, TickType_t xTickCount);
static void prvDeadlineMissedHook(SchedTCB_t *pxTCB, TickType_t xTickCount);
static void prvPeriodicTaskRecreate(SchedTCB_t *pxTCB);
#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */

#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE ||                          \
              schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */

#endif /* configUSE_TICK_HOOK && INCLUDE_xTaskGetIdleTaskHandle &&             \
              INCLUDE_xTaskGetCurrentTaskHandle */

#endif /* schedUSE_SCHEDULER_TASK */

#if (schedDEBUG == 1)
static void prvAddEvent(TaskHandle_t pxTaskHandle, EventType_t pxEventType,
                        TickType_t pxTickCount);
#endif /* schedDEBUG */

/* ================= USER SPACE STARTUP FUNCTIONS ========================= */

/* Initialize schedule tracking variable (xTCBArray) */
void vSchedulerInit(void) {
  prvInitTCBArray();
#if (schedRESOURCES == schedPIP || schedRESOURCES == schedPCP)
  prvInitResourceArrays();
#endif /* schedRESOURCES */
}

/* Creates a periodic task */
void vSchedulerPeriodicTaskCreate(TaskFunction_t pvTaskCode, const char *pcName,
                                  UBaseType_t uxStackDepth, void *pvParameters,
                                  UBaseType_t uxPriority,
                                  TaskHandle_t *pxCreatedTask,
                                  TickType_t xPhaseTick, TickType_t xPeriodTick,
                                  TickType_t xMaxExecTimeTick,
                                  TickType_t xDeadlineTick) {
  // Disable interrupts and enter critical section for task creation
  taskENTER_CRITICAL();
  configASSERT(xTaskCounter < schedMAX_NUMBER_OF_PERIODIC_TASKS);

  SchedTCB_t *pxNewTCB;

  BaseType_t xIndex = prvFindEmptyElementIndexTCB();
  configASSERT(xIndex != -1);

  pxNewTCB = &xTCBArray[xIndex];

  // --- Original Task Code ---
  pxNewTCB->pvTaskCode = pvTaskCode;

  // --- xTaskCreate FIELDS ---
  pxNewTCB->pcName = pcName;
  pxNewTCB->uxStackDepth = uxStackDepth;
  pxNewTCB->pvParameters = pvParameters;
  pxNewTCB->uxPriority = uxPriority;
  pxNewTCB->pxTaskHandle = pxCreatedTask;

  // --- SCHEDULER FIELDS ---
  pxNewTCB->xReleaseTime = xPhaseTick;
  pxNewTCB->xRelativeDeadline = xDeadlineTick;
  pxNewTCB->xPeriod = xPeriodTick;
  pxNewTCB->xMaxExecTime = xMaxExecTimeTick;

  // --- TRACKING FIELDS ---
  pxNewTCB->xLastWakeTime = 0;
  pxNewTCB->xExecutedOnce = pdFALSE;

#if (schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_RMS ||                   \
     schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_DMS)
  // Priority to be assigned by prvSetFixedPriorities
  pxNewTCB->xPriorityIsSet = pdFALSE;
#endif /* schedSCHEDULING_POLICY */

#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)
  pxNewTCB->xWorkIsDone = pdTRUE;
  pxNewTCB->xAbsoluteDeadline = 0;

#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */

#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)
  // Set to 0 after pxTaskCode execution, incremented every tick the task is
  // running by vApplicationTickHook. Set to 0 if missed deadline and
  // recreated. Set to 0 if it is found to be greater than the expected
  // worst case execution time and the xMaxExecTimeExceeded flag is set.
  pxNewTCB->xExecTime = 0;

  // Initialize suspended and exceed time to FALSE. These will be
  // changed if execution time exceeds expected worst case
  // execution time.
  pxNewTCB->xSuspended = pdFALSE;
  pxNewTCB->xMaxExecTimeExceeded = pdFALSE;

#endif /* schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */

#if (schedDEBUG_HEALTH == 1)
  pxNewTCB->xNumJobs = 0;
#endif /* schedDEBUG_HEALTH */

  pxNewTCB->xInUse = pdTRUE;

  xTaskCounter++;

  taskEXIT_CRITICAL();
}

/* Deletes a periodic task */
void vSchedulerPeriodicTaskDelete(TaskHandle_t xTaskHandle) {
  configASSERT(xTaskHandle != nullptr);

  BaseType_t uxIndex = prvGetTCBIndexFromHandle(xTaskHandle);

  configASSERT(uxIndex != -1);

  prvDeleteTCBFromArray(uxIndex);

  xTaskCounter--;

  vTaskDelete(xTaskHandle);
}

/* Starts scheduling tasks. All periodic tasks (including polling server)
 * must have been created with API function before calling this function. */
void vSchedulerStart(void) {

#if (schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_RMS ||                   \
     schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_DMS)
  prvSetFixedPriorities();
#endif /* schedSCHEDULING_POLICY */

#if (schedUSE_SCHEDULER_TASK == 1)
  prvCreateSchedulerTask();
#endif /* schedUSE_SCHEDULER_TASK */

  prvCreateAllTasks();

#if (schedRESOURCES == schedPCP)
  prvSetResourcePrioCeil();
#endif /* schedRESOURCES */

  xSystemStartTime = xTaskGetTickCount();

  vTaskStartScheduler();
}

/* ================= USER SPACE RESOURCE FUNCTIONS ========================= */

#if (schedRESOURCES == schedPIP || schedRESOURCES == schedPCP)
void vSchedulerResourceRegister(void *pxResourceHandle,
                                TaskHandle_t **pxTaskHandleArray,
                                BaseType_t xTaskCount) {
  BaseType_t xEmptyIdx = prvFindEmptyResourceIdx();
  Resource_t *xResource = &xResourceArray[xEmptyIdx];
  xResource->pxResourceHandle = pxResourceHandle;
  for (BaseType_t idx = 0; idx < xTaskCount; idx++) {
    xResourceTaskArray[xEmptyIdx][idx] = pxTaskHandleArray[idx];
  }
  xResource->xTaskCount = xTaskCount;
  xResource->xSemaphoreHandle = xSemaphoreCreateMutex();
}

/* I considered the criticality of this block of code.
 * I was worried about a race condition and preemption of
 * tasks within this block of code. For example, a task
 * might get through the check for a current holding task,
 * but then might get preempted, and by the time it gets
 * to the actual SemaphoreTake function, it would have
 * an incomplete picture.
 *
 * However, in this case, if a
 * task gets preempted inside the code block, that means
 * a task with equal or higher priority preempted it. This
 * means that if a task "misses" the priority comparison,
 * it won't matter because the condition would have resolved
 * false by definition of the preemption requirements.
 *
 * Either way, this implementation should be none-breaking,
 * meaning the sempahore should still work regardless
 * of what happens before it.
 * */
void vSchedulerSemaphoreTake(void *pxResourceHandle) {
  BaseType_t xResourceIdx = prvGetResourceIndexFromHandle(pxResourceHandle);
  Resource_t *xResource = &xResourceArray[xResourceIdx];

  TaskHandle_t xTaskHandle = xTaskGetCurrentTaskHandle();
  BaseType_t xTaskPriority = uxTaskPriorityGet(xTaskHandle);

#if (schedRESOURCES == schedPIP)

  /* This needs to us xSemaphoreGetMutexHolder to handle the race condition
   * between two tasks wanting the same priority. Either a low priority task
   * will "win" and get the semaphore, then get preempted, and
   * xSemaphoreGetMutexHolder will return the low priority task, or the low
   * priority task will get preempted before it acquires the mutex, and the
   * preempting task must have a greater priority, so the priority check
   * would resolve to false anyways and it is not a problem that the low
   * priority task may miss the priority inheritance code section. */
  TaskHandle_t xHolderTask =
      xSemaphoreGetMutexHolder(xResource->xSemaphoreHandle);

  if (xHolderTask != NULL && xHolderTask != xTaskHandle) {
    // A task is currently holding the mutex and it is not this
    // task
    BaseType_t xHolderPriority = uxTaskPriorityGet(xHolderTask);

    if (xTaskPriority > xHolderPriority) {
      // If the requester task has higher priority than
      // the holder task, set the holder task to the
      // higher priority
      vTaskPrioritySet(xHolderTask, xTaskPriority);
      xResource->xCurrPrio = xTaskPriority;
    }
  }

#endif /* schedPIP */

#if (schedRESOURCES == schedPCP)
  /* I changed configUSE_TIME_SLICING in FreeRTOS.h so that
   * FreeRTOS does not use round robin and will not preempt
   * a task with equal priority. This preserves the IPCP
   * deadlock prevention. Theoretically, if we run this line
   * of code, we semaphore should not be taken. */
  if (xTaskPriority < xResource->xPrioCeil) {
    vTaskPrioritySet(xTaskHandle, xResource->xPrioCeil);
  }

  /* Case: Low priority task (prio 1) gets to this point and
   * sets its prio to a resource ceiling (prio 2). It can no
   * longer get preempted by a task with priority <= 2.
   * However, High priority task (prio 3) can preempt the low
   * priority task. If that high priority task wants the same
   * resource, it will get to xSemaphoreTake before the low
   * priority task does.
   *
   * Does this break IPCP? Well the high priority task
   * will not get preempted until it finishes. If another
   * task with prio 2 wants the resource, one of the tasks
   * will "win". Since I disabled round-robin, the prio 2
   * tasks won't preempt each other. In all attempts, the
   * xSemaphoreTake does not block as expected.
   */
#endif /* schedPCP */

  // 1696 semphr.h
  // pxQueue->u.xSemaphore.xMutexHolder = pvTaskIncrementMutexHeldCount();

  EventReport_t xResourceEvent = {0};

  if (xSemaphoreTake(xResource->xSemaphoreHandle, 0) == pdFALSE) {
#if schedDEBUG_RESOURCE

    xResourceEvent.xEventType = BLOCKED_RESOURCE;
    xResourceEvent.xTaskID = prvGetTCBIndexFromHandle(xTaskHandle);
    xResourceEvent.xEventTick = xResourceIdx + 1;
    prvWriteEvent(xResourceEvent);

    xSemaphoreTake(xResource->xSemaphoreHandle, portMAX_DELAY);

#endif /* schedDEBUG_RESOURCE */
  }
  // Tracking purposes only, can't be relied on for atomicity
  // if a task gets preempted between the previous line and
  // this line
  xResource->pxTaskHandle = xTaskHandle;

#if (schedRESOURCES == schedPIP)
  // Whoever just gave us this set prio to 0, setting
  // it to the prio of this task
  xResource->xCurrPrio = xTaskPriority;
#endif /* schedRESOURCES */

#if schedDEBUG_RESOURCE

  xResourceEvent.xEventType = TAKE_RESOURCE;
  xResourceEvent.xTaskID = prvGetTCBIndexFromHandle(xTaskHandle);
  xResourceEvent.xEventTick = xResourceIdx + 1;
  prvWriteEvent(xResourceEvent);

#endif /* schedDEBUG_RESOURCE */
}

void vSchedulerSemaphoreGive(void *pxResourceHandle) {
  BaseType_t xResourceIdx = prvGetResourceIndexFromHandle(pxResourceHandle);
  Resource_t *xResource = &xResourceArray[xResourceIdx];
  TaskHandle_t xTaskHandle = xTaskGetCurrentTaskHandle();

  xResource->pxTaskHandle = NULL;

#if (schedRESOURCES == schedPIP)
  xResource->xCurrPrio = 0;
#endif /* schedPIP */

  xSemaphoreGive(xResource->xSemaphoreHandle);

  BaseType_t xTaskIdx = prvGetTCBIndexFromHandle(xTaskHandle);
  BaseType_t xNextPrio = xTCBArray[xTaskIdx].uxPriority;
  for (BaseType_t idx = 0; idx < schedMAX_RESOURCES; idx++) {
#if (schedRESOURCES == schedPIP)
    if (xResourceArray[idx].pxTaskHandle == xTaskHandle &&
        xResourceArray[idx].xCurrPrio > xNextPrio) {
      xNextPrio = xResourceArray[idx].xCurrPrio;
    }
#endif /* schedPIP */
#if (schedRESOURCES == schedPCP)
    if (xResourceArray[idx].pxTaskHandle == xTaskHandle &&
        xResourceArray[idx].xPrioCeil > xNextPrio) {
      xNextPrio = xResourceArray[idx].xPrioCeil;
    }
#endif /* schedPCP */
  }

#if schedDEBUG_RESOURCE

  EventReport_t xResourceEvent = {0};
  xResourceEvent.xEventType = GIVE_RESOURCE;
  xResourceEvent.xTaskID = prvGetTCBIndexFromHandle(xTaskHandle);
  xResourceEvent.xEventTick = xResourceIdx + 1;
  prvWriteEvent(xResourceEvent);

#endif /* schedDEBUG_RESOURCE */

  vTaskPrioritySet(xTaskHandle, xNextPrio);
}
#endif /* schedRESOURCES */

/* ================= ARRAY MANAGEMENT FUNCTIONS ========================= */

/* Set all xInUse flags to 0 for the whole TCBArray. From cold boot, this
 * appears redudant, but it may be useful in a warm boot scenario where the
 * .bss memory is not reset to 0. This flag effectively acts as a "clear"
 * mechanism where the rest of the fields are considered invalid if xInUse
 * is set to pdFALSE. */
static void prvInitTCBArray(void) {
  UBaseType_t uxIndex;
  for (uxIndex = 0; uxIndex < schedMAX_NUMBER_OF_PERIODIC_TASKS; uxIndex++) {
    xTCBArray[uxIndex].xInUse = pdFALSE;
  }
}

/* Find index for an empty entry in xTCBArray. Returns -1 if there is no
 * empty entry. */
static BaseType_t prvFindEmptyElementIndexTCB(void) {
  UBaseType_t uxIndex;
  for (uxIndex = 0; uxIndex < schedMAX_NUMBER_OF_PERIODIC_TASKS; uxIndex++) {
    if (xTCBArray[uxIndex].xInUse == pdFALSE) {
      return uxIndex;
    }
  }
  return -1;
}

/* Remove a pointer to extended TCB from xTCBArray. */
static void prvDeleteTCBFromArray(BaseType_t xIndex) {
  xTCBArray[xIndex].xInUse = pdFALSE;
}

/* Returns index position in xTCBArray of TCB with same task handle as
 * parameter. */
static BaseType_t prvGetTCBIndexFromHandle(TaskHandle_t xTaskHandle) {
  // static xIndex is used to save the xIndex value across function calls.
  // The next prvGetTCBIndexFromHandle will start at the previous xIndex.
  // This is useful if the same task is searched in a row or we are
  // iterating through the array else where but we can't guarantee the
  // order of xTCBArray.
  static BaseType_t xIndex = 0;
  BaseType_t xIterator;

  for (xIterator = 0; xIterator < schedMAX_NUMBER_OF_PERIODIC_TASKS;
       xIterator++) {

    if (xTCBArray[xIndex].xInUse == pdTRUE &&
        *xTCBArray[xIndex].pxTaskHandle == xTaskHandle) {
      return xIndex;
    }

    xIndex++;
    if (xIndex == schedMAX_NUMBER_OF_PERIODIC_TASKS) {
      xIndex = 0;
    }
  }
  return -1;
}

#if (schedRESOURCES == schedPIP || schedRESOURCES == schedPCP)
/* ================= RESOURCE ARRAY MANAGEMENT FUNCTIONS ================== */

static void prvInitResourceArrays() {
  for (BaseType_t idx = 0; idx < schedRESOURCES; idx++) {
    xResourceArray[idx].xTaskCount = 0;
  }
}

/* Find index for an empty entry in xTCBArray. Returns -1 if there is no
 * empty entry. */
static BaseType_t prvFindEmptyResourceIdx(void) {
  UBaseType_t uxIndex;
  for (uxIndex = 0; uxIndex < schedMAX_RESOURCES; uxIndex++) {
    if (xResourceArray[uxIndex].xTaskCount == 0) {
      return uxIndex;
    }
  }
  return -1;
}

/* Returns index position in xTCBArray of TCB with same task handle as
 * parameter. */
static BaseType_t prvGetResourceIndexFromHandle(void *xResourceHandle) {
  for (BaseType_t xIterator = 0; xIterator < schedMAX_RESOURCES; xIterator++) {
    if (xResourceArray[xIterator].xTaskCount != 0 &&
        xResourceArray[xIterator].pxResourceHandle == xResourceHandle) {
      return xIterator;
    }
  }
  return -1;
}

#endif /* schedRESOURCES */

/* ================= REQUIRED SCHEDULE FUNCTIONS =========================
 */

/* Task code wrapper. Every xTaskCreate uses this function.
 * The wrapper identifies which task should be run
 * based on acquiring the task handle on the first run
 * of the task (xTaskGetCurrentTaskHandle). */
static void prvPeriodicTaskCode(void *pvParameters) {

  SchedTCB_t *pxThisTask;

  TaskHandle_t xCurrentTaskHandle = xTaskGetCurrentTaskHandle();
  configASSERT(xCurrentTaskHandle != nullptr);

  BaseType_t uxIndex = prvGetTCBIndexFromHandle(xCurrentTaskHandle);
  configASSERT(uxIndex != -1);

  pxThisTask = &xTCBArray[uxIndex];

  if (pxThisTask->xExecutedOnce == pdFALSE) {

    pxThisTask->xLastWakeTime = xSystemStartTime + pxThisTask->xReleaseTime;

#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)
    pxThisTask->xAbsoluteDeadline =
        pxThisTask->xLastWakeTime + pxThisTask->xRelativeDeadline;
#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */
    if (pxThisTask->xReleaseTime > 0) {
      TickType_t xTempSystemStartTime = xSystemStartTime;
      xTaskDelayUntil(&xTempSystemStartTime, pxThisTask->xReleaseTime);
    }

    pxThisTask->xExecutedOnce = pdTRUE;
  }

  for (;;) {

#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)
    // Flag for deadline detection, set to false while executing
    // task code
    pxThisTask->xWorkIsDone = pdFALSE;
#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */

    /* Execute the task function specified by the user. */
    pxThisTask->pvTaskCode(pvParameters);

#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)
    // xWorkIsDone is used for the edge case where the memory accesses
    // and calculation of xAbsoluteDeadline takes addiitonal ticks past
    // the deadline. xWorkIsDone is more simple and will therefore be
    // a more reliable indicator of when the actual task ended.
    pxThisTask->xWorkIsDone = pdTRUE;
    pxThisTask->xAbsoluteDeadline = pxThisTask->xLastWakeTime +
                                    pxThisTask->xPeriod +
                                    pxThisTask->xRelativeDeadline;
#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */

#if (schedDEBUG_HEALTH)
    pxThisTask->xNumJobs++;
#endif /* schedDEBUG_HEALTH */

#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)
    pxThisTask->xExecTime = 0;
#endif /* schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */

    xTaskDelayUntil(&pxThisTask->xLastWakeTime, pxThisTask->xPeriod);
  }
}

/* Creates all periodic tasks stored in TCB array, or TCB list. */
static void prvCreateAllTasks(void) {
  SchedTCB_t *pxTCB;

  BaseType_t xIndex;
  for (xIndex = 0; xIndex < xTaskCounter; xIndex++) {
    configASSERT(xTCBArray[xIndex].xInUse == pdTRUE);

    pxTCB = &xTCBArray[xIndex];

    BaseType_t xReturnValue = xTaskCreate(
        prvPeriodicTaskCode, pxTCB->pcName, pxTCB->uxStackDepth,
        pxTCB->pvParameters, pxTCB->uxPriority, pxTCB->pxTaskHandle);
    (void)xReturnValue;

    configASSERT(xReturnValue == pdPASS);
  }
}

/* ================= SCHEDULE POLICY FUNCTION ========================= */

#if (schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_RMS ||                   \
     schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_DMS)
/* Set the fixed priorities for all tasks according to either
 * RMS or DMS. */
static void prvSetFixedPriorities(void) {
  BaseType_t xIter, xIndex;
  TickType_t xShortest, xPreviousShortest = 0;
  SchedTCB_t *pxShortestTaskPointer, *pxTCB;

#if (schedUSE_SCHEDULER_TASK == 1)
  // schedSCHEDULER_PRIORITY is configMAX_PRIORITIES - 1
  BaseType_t xHighestPriority = schedSCHEDULER_PRIORITY;
#else
  BaseType_t xHighestPriority = configMAX_PRIORITIES;
#endif /* schedUSE_SCHEDULER_TASK */

  // Assign a new pirority to a task every loop iteration
  for (xIter = 0; xIter < xTaskCounter; xIter++) {
    // Set xShortest to highest delay so that any period is shorter.
    xShortest = portMAX_DELAY;

    // Find current shortest period task without priority set
    for (xIndex = 0; xIndex < xTaskCounter; xIndex++) {

      pxTCB = &xTCBArray[xIndex];
      configASSERT(pxTCB->xInUse != pdFALSE);

#if (schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_RMS)

      // If this task's priority is not set and the PERIOD is less than
      // the current shortest PERIOD, set this task as the current
      // shortest-PERIOD task without a priority assignment.
      if (pxTCB->xPriorityIsSet == pdFALSE && pxTCB->xPeriod < xShortest) {
        xShortest = pxTCB->xPeriod;
        pxShortestTaskPointer = pxTCB;
      }
#endif /* schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_RMS */

#if (schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_DMS)

      // If this task's priority is not set and the relative DEADLINE is
      // less than the current shortest DEADLINE, set this task as the
      // current shortest-DEADLINE task without a priority assignment.
      if (pxTCB->xPriorityIsSet == pdFALSE &&
          pxTCB->xRelativeDeadline < xShortest) {
        xShortest = pxTCB->xRelativeDeadline;
        pxShortestTaskPointer = pxTCB;
      }

#endif /* schedSCHEDULING_POLICY == schedSCHEDULING_POLICY_DMS */
    }

    // This handles cases where two tasks have the same period and are
    // both assigned the same priority
    if (xShortest != xPreviousShortest) {
      // Make sure priority doesn't fall below zero. With the scheduling
      // task having the second-highest priority (configMAX_PRIORITIES - 1),
      // and every task having a lower piroirty than that
      // (schedSCHEDULER_PRIORITY - 1), that leaves the highest-priority
      // task to be 2. This current code will assign priority 2 to the
      // highest-priority task, and priority 1 to the second-highest, and
      // priority 0 to the rest.
      if (xHighestPriority > 0) {
        xHighestPriority--;
      }
      xPreviousShortest = xShortest;
    }

    pxShortestTaskPointer->uxPriority = xHighestPriority;
    pxShortestTaskPointer->xPriorityIsSet = pdTRUE;
  }
}
#endif /* schedSCHEDULING_POLICY */

/* ================= PRIO CEIL FUNCTION ========================= */

#if (schedRESOURCES == schedPCP)

static void prvSetResourcePrioCeil() {
  // Iterate through all resource structs
  for (BaseType_t resIdx = 0; resIdx < schedMAX_RESOURCES; resIdx++) {
    BaseType_t maxPrio = 0;

    // Iterate through all task structs
    for (BaseType_t taskIdx = 0; taskIdx < schedMAX_NUMBER_OF_PERIODIC_TASKS;
         taskIdx++) {

      // If this task struct is in use, proceed
      if (xTCBArray[taskIdx].xInUse) {

        // Iterate through the Resource -> Task Array struct
        // 2D array, first index is resource, second is a pointer
        // to a task handle (matches pxTaskHandle in task struct)
        for (BaseType_t resTaskIdx = 0;
             resTaskIdx < xResourceArray[resIdx].xTaskCount; resTaskIdx++) {

          // If we find this task associated to the resource
          if (*xTCBArray[taskIdx].pxTaskHandle ==
              *xResourceTaskArray[resIdx][resTaskIdx]) {

            // If the associated task's priority is greater than
            // the current max priority of the resource, set
            // maxPrio
            if (xTCBArray[taskIdx].uxPriority > maxPrio) {
              maxPrio = xTCBArray[taskIdx].uxPriority;
            }

            // We found the task, so we can break
            break;
          }
        }
      }
    }

    // Set the priority ceiling to the maximum priority of
    // all associated task priorities
    xResourceArray[resIdx].xPrioCeil = maxPrio;
  }
}

#endif /* schedRESOURCES */

#if (schedUSE_SCHEDULER_TASK == 1)

#if (configUSE_TICK_HOOK && INCLUDE_xTaskGetIdleTaskHandle &&                  \
     INCLUDE_xTaskGetCurrentTaskHandle)

/* Called every software tick.
 *
 * schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1
 *
 * Increment xExecTime and check if the current task has exceeded its
 * allocated max executiont time. Run prvExecTimeExceedHook to set
 * flags and wake scheduler task for suspension and rescheduling.
 *
 * schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1
 *
 * Runs prvWakeScheduler periodically to wake scheduler task
 * for deadline checks (schedSCHEDULER_TASK_PERIOD).
 */
void vApplicationTickHook(void) {
  TaskHandle_t xCurrentTaskHandle = xTaskGetCurrentTaskHandle();
  BaseType_t idx = prvGetTCBIndexFromHandle(xCurrentTaskHandle);

#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)
  if (idx != -1) {
    SchedTCB_t *pxCurrentTask = &xTCBArray[idx];
    pxCurrentTask->xExecTime++;

    if (pxCurrentTask->xMaxExecTime <= pxCurrentTask->xExecTime + 1) {
      if (pdFALSE == pxCurrentTask->xMaxExecTimeExceeded) {
        if (pdFALSE == pxCurrentTask->xSuspended) {
          prvExecTimeExceedHook(xTaskGetTickCountFromISR(), pxCurrentTask);
        }
      }
    }
#endif /* schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */
  }

#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1 ||                    \
     schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)
  xSchedulerWakeCounter++;
  if (xSchedulerWakeCounter == schedSCHEDULER_TASK_PERIOD) {
    xSchedulerWakeCounter = 0;
    prvWakeScheduler();
  }
#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */
}

#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1 ||                          \
     schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)

#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)
/* Set xSuspended flag, xAbsoluteUnblockTime, called when execution time
 * error is found by vApplicationTickHook.
 * Wake scheduler task for actual suspension and rescheduling. */
static void prvExecTimeExceedHook(TickType_t xTickCount,
                                  SchedTCB_t *pxCurrentTask) {
  pxCurrentTask->xMaxExecTimeExceeded = pdTRUE;
  pxCurrentTask->xSuspended = pdTRUE;
  pxCurrentTask->xAbsoluteUnblockTime =
      pxCurrentTask->xLastWakeTime + pxCurrentTask->xPeriod;
  pxCurrentTask->xExecTime = 0;

  BaseType_t xHigherPriorityTaskWoken;
  vTaskNotifyGiveFromISR(xSchedulerHandle, &xHigherPriorityTaskWoken);
  xTaskResumeFromISR(xSchedulerHandle);
}
#endif /* schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */

/* Wake up scheduler for deadline checks and recreating suspended
 * takss from exeuction time errors.
 * Called periodically by vApplicationTickHook */
static void prvWakeScheduler(void) {
  BaseType_t xHigherPriorityTaskWoken;
  vTaskNotifyGiveFromISR(xSchedulerHandle, &xHigherPriorityTaskWoken);
  xTaskResumeFromISR(xSchedulerHandle);
}

/* Create scheduler task. Called by vSchedulerStart. */
static void prvCreateSchedulerTask(void) {
  xTaskCreate((TaskFunction_t)prvSchedulerFunction, "Scheduler",
              schedSCHEDULER_TASK_STACK_SIZE, NULL, schedSCHEDULER_PRIORITY,
              &xSchedulerHandle);
#if (schedDEBUG == 1)
  taskENTER_CRITICAL();
  for (uint8_t idx = 0; idx < schedEVENT_ARRAY_SIZE; idx++) {
    xEventReportArray[idx].xSync = 0b1011;
  }
  taskEXIT_CRITICAL();
  xTaskCreate((TaskFunction_t)prvSerialTask, "Serial", 300, NULL, 1,
              &xSerialHandle);
#endif /* schedDEBUG */
}

/* Scheduler task. Awoken by prvExecTimeExceedHook and prvWakeScheduler
 * for execution time errors and deadline checks respectively. */
static void prvSchedulerFunction(void *pvParameters) {

  for (;;) {
    TickType_t xTickCount = xTaskGetTickCount();
    SchedTCB_t *pxTCB;
    BaseType_t uxIndex;

    // Check for timing errors for all tasks.
    for (uxIndex = 0; uxIndex < schedMAX_NUMBER_OF_PERIODIC_TASKS; uxIndex++) {
      pxTCB = &xTCBArray[uxIndex];
      if (pxTCB->xInUse) {
        prvSchedulerCheckTimingError(xTickCount, pxTCB);
      }
    }

    xSchedulerJobs = xSchedulerJobs + 1;

    // Sleep until awoken
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  }
}

void prvSerialTask(void *pvParameters) {
  EventReport_t xEventReportCopy;
  BaseType_t xEventCount = 0;
#if (schedDEBUG_HEALTH == 1)
  EventReport_t xHealthEvent = {0};
  EventReport_t xUsageEvent = {0};
  uint8_t counter = 0;
#endif /* schedDEBUG_HEALTH */

  for (;;) {
#if (schedDEBUG_HEALTH == 1)
    xHealthEvent.xEventType = EVENT_BUFFER_OCCUPANCY;
    xHealthEvent.xEventTick = (xEventReportArrayIndex - xEventReportReadIndex) &
                              (schedEVENT_ARRAY_SIZE - 1);
    xHealthEvent.xTaskID = 254;
    prvWriteEvent(xHealthEvent);

    uint32_t ulTotalRunTime;

    // This returns the actual number of tasks but we pass a buffer based on
    // the maximum number of tasks plus 5 for schedule, serial and other
    // tasks
    UBaseType_t uxRealTaskCount = uxTaskGetSystemState(
        pxTaskStatusArray, schedMAX_NUMBER_OF_PERIODIC_TASKS + 5,
        &ulTotalRunTime);

    xUsageEvent.xEventType = TOTAL_MICRO;
    xUsageEvent.xTaskID = 254;
    xUsageEvent.xEventTick = ulTotalRunTime;

    prvWriteEvent(xUsageEvent);

    counter = counter + 1;

    // Run every 16 times
    if ((counter & (32 - 1)) == 0) {
      for (UBaseType_t idx = 0; idx < uxRealTaskCount; idx++) {
        uint8_t taskID = prvGetTaskID(pxTaskStatusArray[idx].xHandle);
        xUsageEvent.xEventType = TASK_MICRO;
        xUsageEvent.xTaskID = taskID;
        xUsageEvent.xEventTick = pxTaskStatusArray[idx].ulRunTimeCounter;

        prvWriteEvent(xUsageEvent);

        if (taskID != 253) {
          xUsageEvent.xEventType = TASK_JOBS;

          if (taskID <= schedMAX_NUMBER_OF_PERIODIC_TASKS) {
            xUsageEvent.xEventTick = xTCBArray[taskID].xNumJobs;
          } else if (taskID == 255) {
            xUsageEvent.xEventTick = xSchedulerJobs;
          } else if (taskID == 254) {
            xUsageEvent.xEventTick = xSerialJobs;
          } else {
            xUsageEvent.xEventTick = 0;
          }
          prvWriteEvent(xUsageEvent);
        }
      }
    }

#endif /* schedDEBUG_HEALTH */

    while ((xEventReportReadIndex != xEventReportArrayIndex) &&
           (Serial.availableForWrite() >= sizeof(EventReport_t))) {
      taskENTER_CRITICAL();
      // Cast to EventReport_t* due to volatility. Since this is a critical
      // section and we need a copy, this should be fine.
      xEventReportCopy =
          *(EventReport_t *)&xEventReportArray[xEventReportReadIndex];
      xEventReportReadIndex =
          (xEventReportReadIndex + 1) & (schedEVENT_ARRAY_SIZE - 1);
      taskEXIT_CRITICAL();
      Serial.write((uint8_t *)&xEventReportCopy, sizeof(EventReport_t));
      xEventCount = xEventCount + 1;
    }

    xSerialJobs = xSerialJobs + 1;

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

/* Called by prvSchedulerFunction. Runs for execution time errors and
 * deadline checks. */
static void prvSchedulerCheckTimingError(TickType_t xTickCount,
                                         SchedTCB_t *pxTCB) {
#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)
  /* Check for deadline errors */
  prvCheckDeadline(pxTCB, xTickCount);
#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */

#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)
  /* Check for exeuction time error flags */

  /* Suspend tasks with execution time errors */
  if (pxTCB->xMaxExecTimeExceeded == pdTRUE) {
    pxTCB->xMaxExecTimeExceeded = pdFALSE;
    vTaskSuspend(*pxTCB->pxTaskHandle);
#if (schedDEBUG == 1)
    prvAddEvent(*pxTCB->pxTaskHandle, SUSPEND, xTickCount);
#endif /* schedDEBUG */
  }

  /* Resume suspended tasks after unblock time */
  if (pxTCB->xSuspended == pdTRUE) {
    if ((signed)(pxTCB->xAbsoluteUnblockTime - xTickCount) <= 0) {
      pxTCB->xSuspended = pdFALSE;
      pxTCB->xLastWakeTime = xTickCount;
      vTaskResume(*pxTCB->pxTaskHandle);
#if (schedDEBUG == 1)
      prvAddEvent(*pxTCB->pxTaskHandle, RESUME, xTickCount);
#endif /* schedDEBUG */
    }
  }
#endif /* schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */

  return;
}

#if (schedUSE_TIMING_ERROR_DETECTION_DEADLINE == 1)

/* Check for deadline errors (task has executed once, has started task
 * work but not finished yet, and the current tick is greater
 * than the absolute deadline of the task). */
static void prvCheckDeadline(SchedTCB_t *pxTCB, TickType_t xTickCount) {
  if (pxTCB->xExecutedOnce == pdTRUE && pxTCB->xWorkIsDone == pdFALSE &&
      xTickCount > pxTCB->xAbsoluteDeadline + 1) {
    prvDeadlineMissedHook(pxTCB, xTickCount);
  }
}

/* Called when a deadline of a periodic task is missed.
 * Delete task, reset flags/counters, push deadline to next period, recreate
 * task. */
static void prvDeadlineMissedHook(SchedTCB_t *pxTCB, TickType_t xTickCount) {
  vTaskDelete(*pxTCB->pxTaskHandle);

#if (schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME == 1)
  // Reset xExecTime since we are canceling and rescheduling this task.
  pxTCB->xExecTime = 0;
#endif /* schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */

  // Reset flags for recreation
  pxTCB->xWorkIsDone = pdTRUE;
  pxTCB->xSuspended = pdFALSE;
  pxTCB->xMaxExecTimeExceeded = pdFALSE;
  pxTCB->xLastWakeTime = pxTCB->xLastWakeTime + pxTCB->xPeriod;
  pxTCB->xAbsoluteDeadline = pxTCB->xLastWakeTime + pxTCB->xRelativeDeadline;

  prvPeriodicTaskRecreate(pxTCB);

#if (schedDEBUG == 1)
  prvAddEvent(*pxTCB->pxTaskHandle, RECREATE, xTickCount);
#endif /* schedDEBUG */
}

/* Recreate deleted task from deadline error (xTCBArray entry still
 * has data) */
static void prvPeriodicTaskRecreate(SchedTCB_t *pxTCB) {
  BaseType_t xReturnValue =
      xTaskCreate(prvPeriodicTaskCode, pxTCB->pcName, pxTCB->uxStackDepth,
                  pxTCB->pvParameters, pxTCB->uxPriority, pxTCB->pxTaskHandle);
  (void)xReturnValue;

  configASSERT(xReturnValue == pdPASS);
}

#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE */

#endif /* schedUSE_TIMING_ERROR_DETECTION_DEADLINE ||                          \
              schedUSE_TIMING_ERROR_DETECTION_EXECUTION_TIME */

#endif /* configUSE_TICK_HOOK && INCLUDE_xTaskGetIdleTaskHandle &&             \
              INCLUDE_xTaskGetCurrentTaskHandle */

#endif /* schedUSE_SCHEDULER_TASK */

#if (schedDEBUG == 1)
static void prvAddEvent(TaskHandle_t pxTaskHandle, EventType_t pxEventType,
                        TickType_t pxTickCount) {
  EventReport_t xEventTemp = {0};
  xEventTemp.xTaskID = prvGetTaskID(pxTaskHandle);
  xEventTemp.xEventType = (uint8_t)pxEventType;
  xEventTemp.xEventTick = pxTickCount;
  prvWriteEvent(xEventTemp);
}

static uint8_t prvGetTaskID(TaskHandle_t pxTaskHandle) {
  uint8_t xTaskID;
  BaseType_t uxIndex = prvGetTCBIndexFromHandle(pxTaskHandle);
  if (uxIndex == -1) {
    if (pxTaskHandle == xSchedulerHandle) {
      xTaskID = 255;
    } else if (pxTaskHandle == xSerialHandle) {
      xTaskID = 254;
    } else if (pxTaskHandle == xTaskGetIdleTaskHandle()) {
      xTaskID = 253;
    } else {
      xTaskID = 252;
    }
  } else {
    xTaskID = (uint8_t)uxIndex;
  }
  return xTaskID;
}

static void prvWriteEvent(EventReport_t xEventReport) {
  taskENTER_CRITICAL();
  xEventReportArray[xEventReportArrayIndex].xEventType =
      xEventReport.xEventType;
  xEventReportArray[xEventReportArrayIndex].xTaskID = xEventReport.xTaskID;
  xEventReportArray[xEventReportArrayIndex].xEventTick =
      xEventReport.xEventTick;
  xEventReportArrayIndex =
      (xEventReportArrayIndex + 1) & (schedEVENT_ARRAY_SIZE - 1);
  taskEXIT_CRITICAL();
}

#if (configUSE_TRACE_FACILITY == 1)
extern "C" {
void vTaskSwitchIn(void *pxCurrentTCB) {
  TaskHandle_t xCurrentTask = (TaskHandle_t)pxCurrentTCB;
  TickType_t xCurrentTick = xTaskGetTickCountFromISR();

  prvAddEvent(xCurrentTask, SWITCH_IN, xCurrentTick);
}
}
#endif /* configUSE_TRACE_FACILITY */
#endif /* schedDEBUG */
