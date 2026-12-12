/* SPDX-License-Identifier: MIT */
#ifndef AGXW_VSYNC_SCHEDULE_H
#define AGXW_VSYNC_SCHEDULE_H

#include <stdint.h>

/* FAILURE-MODES-vsync-schedule.md (V2, V3, V7, V9).  Decides the next due
 * point for the CRTC_VSYNC one-shot timer when its callback runs.  All values
 * are performance-counter ticks.
 *
 * StoredDue is the due point of the most recent arm.  If it is more than half
 * a period in the future, a newer arm (a swap-completion re-phase) replaced
 * the tick that fired, and the callback must leave the timer alone (V7).
 * Otherwise the schedule advances by one period from StoredDue, skipping whole
 * periods already past (V3); a schedule more than four periods behind (unset
 * or stale) restarts one period from now.
 *
 * Returns 1 and writes *Next when the caller should arm, 0 when it should not. */
static inline int agxw_vsync_callback_next_due(int64_t StoredDue, int64_t Now,
                                               int64_t Period, int64_t *Next)
{
    int64_t next;

    if (Period <= 0 || Next == 0)
        return 0;
    if (StoredDue - Now > Period / 2)
        return 0;
    next = StoredDue + Period;
    if (Now - next > 4 * Period) {
        next = Now + Period;
    } else if (next <= Now) {
        next += ((Now - next) / Period + 1) * Period;
    }
    *Next = next;
    return 1;
}

#endif /* AGXW_VSYNC_SCHEDULE_H */
