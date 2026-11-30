"""Localization health decisions shared by navigation and region jobs.

NDT probability is scene-dependent and cannot be used alone as a global
localization-health signal. This pure helper combines the authoritative
Lightning signals:

* NDT confidence and its freshness;
* Lightning's LocalizationStatus and its freshness.
"""

from dataclasses import dataclass


LOC_IDLE = 0
LOC_INITIALIZING = 1
LOC_GOOD = 2
LOC_FOLLOWING_DR = 3
LOC_FAIL = 4

STATE_HEALTHY = "healthy"
STATE_DEGRADED = "degraded"
STATE_LOST = "lost"
STATE_INITIALIZING = "initializing"


@dataclass(frozen=True)
class LocalizationHealth:
    state: str
    source: str
    reason: str

    @property
    def can_start(self):
        return self.state == STATE_HEALTHY


def _fresh(timestamp, now, timeout_s):
    return timestamp > 0.0 and now - timestamp <= timeout_s


def assess_localization(
    *,
    confidence_percent,
    confidence_time,
    loc_status,
    loc_status_time,
    now,
    min_confidence_percent,
    signal_stale_s=3.0,
):
    """Return localization health from fresh Lightning signals.

    All timestamps use the same monotonic clock. Wall matching is diagnostic
    only and deliberately has no vote here.
    """
    conf_fresh = _fresh(confidence_time, now, signal_stale_s)
    status_seen = loc_status is not None and loc_status_time > 0.0
    status_fresh = status_seen and _fresh(loc_status_time, now, signal_stale_s)

    if status_seen and not status_fresh:
        return LocalizationHealth(STATE_LOST, "none", "loc_status_stale")

    if status_fresh:
        if loc_status == LOC_GOOD:
            if not conf_fresh:
                return LocalizationHealth(
                    STATE_DEGRADED, "lidar", "confidence_stale"
                )
            if confidence_percent < min_confidence_percent:
                return LocalizationHealth(
                    STATE_DEGRADED, "lidar", "confidence_low"
                )
            return LocalizationHealth(STATE_HEALTHY, "lidar", "loc_good")
        if loc_status == LOC_FOLLOWING_DR:
            return LocalizationHealth(
                STATE_DEGRADED, "dr", "loc_following_dr"
            )
        if loc_status == LOC_INITIALIZING:
            return LocalizationHealth(
                STATE_INITIALIZING, "lidar", "loc_initializing"
            )
        if loc_status == LOC_FAIL:
            return LocalizationHealth(STATE_LOST, "dr", "loc_fail")
        if loc_status == LOC_IDLE:
            return LocalizationHealth(STATE_LOST, "none", "loc_idle")
        return LocalizationHealth(
            STATE_DEGRADED, "unknown", f"loc_status_{loc_status}"
        )

    # Compatibility with Lightning builds that do not publish loc_status.
    if conf_fresh:
        if confidence_percent >= min_confidence_percent:
            return LocalizationHealth(
                STATE_HEALTHY, "lidar_legacy", "confidence_only"
            )
        return LocalizationHealth(
            STATE_DEGRADED, "lidar_legacy", "confidence_low"
        )
    return LocalizationHealth(STATE_LOST, "none", "signals_stale")
