from diagnostic_msgs.msg import DiagnosticStatus
from surgisuture_bringup.system_diagnostics_node import (
    HealthThresholds,
    HostMetrics,
    collect_host_metrics,
    evaluate_host_health,
    parse_meminfo,
)


def test_parse_meminfo():
    sample = (
        'MemTotal:        7654321 kB\n'
        'MemFree:          200000 kB\n'
        'MemAvailable:    4194304 kB\n'
        'SwapTotal:             0 kB\n'
    )
    total_mib, avail_mib, swap_mib = parse_meminfo(sample)
    assert round(avail_mib, 1) == 4096.0
    assert swap_mib == 0.0
    assert total_mib > 7000.0


def test_evaluate_host_health_levels():
    thresholds = HealthThresholds()

    ok_metrics = HostMetrics(
        mem_total_mib=7400.0,
        mem_available_mib=4000.0,
        swap_total_mib=0.0,
        disk_free_gib=60.0,
        disk_used_pct=45.0,
        load_avg_1m=1.0,
        cpu_count=6,
        max_temp_c=52.0,
        thermal_readings_c={'cpu': 52.0},
    )
    level, _ = evaluate_host_health(ok_metrics, thresholds)
    assert level == DiagnosticStatus.OK

    warn_metrics = HostMetrics(
        mem_total_mib=7400.0,
        mem_available_mib=800.0,
        swap_total_mib=0.0,
        disk_free_gib=60.0,
        disk_used_pct=45.0,
        load_avg_1m=1.0,
        cpu_count=6,
        max_temp_c=55.0,
        thermal_readings_c={'cpu': 55.0},
    )
    level, msg = evaluate_host_health(warn_metrics, thresholds)
    assert level == DiagnosticStatus.WARN
    assert 'low RAM' in msg

    err_metrics = HostMetrics(
        mem_total_mib=7400.0,
        mem_available_mib=400.0,
        swap_total_mib=0.0,
        disk_free_gib=60.0,
        disk_used_pct=45.0,
        load_avg_1m=1.0,
        cpu_count=6,
        max_temp_c=88.0,
        thermal_readings_c={'cpu': 88.0},
    )
    level, msg = evaluate_host_health(err_metrics, thresholds)
    assert level == DiagnosticStatus.ERROR
    assert 'over-temperature' in msg


def test_collect_real_host_metrics():
    metrics = collect_host_metrics('/')
    assert metrics.mem_total_mib > 0.0
    assert metrics.disk_free_gib > 0.0
    assert metrics.cpu_count >= 1
