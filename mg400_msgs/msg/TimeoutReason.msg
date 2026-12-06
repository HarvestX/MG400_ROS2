# Default for success and other failures, including a completion timeout with no RUNNING observed.
uint8 TIMEOUT_NONE=0
# The start wait expired before RUNNING was observed.
uint8 TIMEOUT_WAITING_FOR_RUNNING=1
# The completion wait expired after RUNNING was observed.
uint8 TIMEOUT_COMPLETION_AFTER_RUNNING=2

uint8 reason 0
