"""Metrics from saved logs. Controls are left-held over each integration interval."""
import io
import json
import numpy as np

FIELDS = """t x y psi u v r distance ed theta fx_cmd mz_cmd req_p req_s lim_p lim_s
del_p del_s rho_p rho_s gamma_p gamma_s fx mz clip_p clip_s fallback update_us""".split()


def unpack(data):
    with np.load(io.BytesIO(data), allow_pickle=False) as saved:
        return json.loads(str(saved["metadata"])), dict(zip(FIELDS, saved["samples"].T))


def metrics(meta, log):
    t = log["t"]
    dt = np.diff(t)
    marker = meta["fault_onset_s"]
    assert np.all(dt > 0) and np.any(np.isclose(t, marker, atol=1e-10))
    theta = np.arctan2(np.sin(log["theta"]), np.cos(log["theta"]))
    ed = log["ed"]
    speed = np.hypot(log["u"], log["v"])
    inside = ((np.abs(ed) <= .10) & (np.abs(theta) <= np.deg2rad(5))
              & (speed <= .05) & (np.abs(log["r"]) <= np.deg2rad(2)))
    holds = np.logical_and.accumulate(inside[::-1])[::-1]
    eligible = np.flatnonzero(holds & (t >= marker) & (t <= t[-1]-2))
    settled = float(t[eligible[0]]-marker) if eligible.size else None
    after = t >= marker
    def rms(signal):
        return np.sqrt(np.trapz(signal[after]**2, t[after]) / (t[-1]-marker))
    def integral(signal):
        return float(np.dot(dt, signal[:-1]))
    def effort(kind):
        return integral(log[kind+"_p"]**2 + log[kind+"_s"]**2)
    def peak(kind):
        return max(np.max(np.abs(log[kind+"_p"][:-1])), np.max(np.abs(log[kind+"_s"][:-1])))
    timing = log["update_us"][:-1]
    return dict(run=meta["run"], controller=meta["controller"], target_m=meta["target_m"],
                condition=meta["condition"], success=int(settled is not None),
                settling_s=settled if settled is not None else "unreached",
                rms_distance_m=rms(ed), rms_heading_deg=np.rad2deg(rms(theta)),
                final_distance_error_m=ed[-1], final_heading_error_deg=np.rad2deg(theta[-1]),
                final_speed_m_s=speed[-1], final_yaw_rate_deg_s=np.rad2deg(log["r"][-1]),
                min_distance_m=min(log["distance"]), overshoot_m=max(0., -min(ed)),
                peak_requested_N=peak("req"), requested_N2s=effort("req"),
                peak_delivered_N=peak("del"), delivered_N2s=effort("del"),
                clip_port_pct=100*integral(log["clip_p"])/(t[-1]-t[0]),
                clip_starboard_pct=100*integral(log["clip_s"])/(t[-1]-t[0]),
                fallback_updates=int(np.count_nonzero(log["fallback"][:-1])),
                median_update_us=np.median(timing), p95_update_us=np.percentile(timing,95))
