#ifndef ACQUISITION_CONFIG_H
#define ACQUISITION_CONFIG_H

/* 1000 ms (1 Hz, 73 B/s): sized for 2 km LoRa @ 1.2 kbps (also safe @ default 2.4 kbps).
 * Use 500U (2 Hz, 146 B/s) only when air rate >= 2.4 kbps and LOS margin is verified. */
#define TELEMETRY_PERIOD_MS        1000U
#define BLACKBOX_PERIOD_MS         20U
#define LORA_AUX_IDLE_HIGH         0U
#define LORA_USE_AUX               1U
#define MIC_SAMPLE_RATE_HZ         16000U
#define RECORD_SWITCH_DEBOUNCE_MS  30U
#define BUZZER_ACTIVE_HIGH         1U
#define SELFTEST_WARMUP_MS         2000U
#define SELFTEST_REPEAT_ALARM_MS   0U
#define TELEMETRY_TASK_PRIO        3U
#define CONTROL_TASK_PRIO          2U
#define TELEMETRY_TASK_STACK_WORDS 1024U
#define CONTROL_TASK_STACK_WORDS   1024U
#define TELEMETRY_POLL_SLEEP_MS    2U

#endif
