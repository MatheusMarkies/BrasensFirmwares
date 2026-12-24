#ifndef BRASENS_SENSOR_CAPTURE_SCHEDULE_H
#define BRASENS_SENSOR_CAPTURE_SCHEDULE_H
#include "SensorPowerPolicy.h"

#define SENSOR_CAPTURE_INTERVAL_MS 900000U
#define SENSOR_CAPTURE_WAKE_RETRY_MS 5000U

typedef struct {
    uint32_t lastStartedMs;
    uint32_t wakeRetryDue;
    uint8_t first;
    uint8_t wakeRetryPending;
} SensorCaptureSchedule;

static inline uint32_t SensorCaptureSchedule_Deadline(const SensorCaptureSchedule *schedule,uint32_t now) {
    if(schedule->wakeRetryPending)return schedule->wakeRetryDue;
    return schedule->first?now:schedule->lastStartedMs+SENSOR_CAPTURE_INTERVAL_MS;
}
static inline int SensorCaptureSchedule_Ready(const SensorCaptureSchedule *schedule,uint32_t now) {
    return !SensorDeadline_Remaining(now,SensorCaptureSchedule_Deadline(schedule,now));
}
static inline void SensorCaptureSchedule_WakeResult(SensorCaptureSchedule *schedule,
                                                    uint32_t startedMs,uint32_t finishedMs,int success) {
    if(success) {
        schedule->lastStartedMs=startedMs;
        schedule->first=0;
        schedule->wakeRetryPending=0;
    } else {
        /* A failed wake-up has not started a new acquisition interval. */
        schedule->wakeRetryDue=finishedMs+SENSOR_CAPTURE_WAKE_RETRY_MS;
        schedule->wakeRetryPending=1;
    }
}
#endif
