#!/usr/bin/env python3
"""Stable evaluation CLI and API; implementation is separated by responsibility."""
from g1_nav.evaluation.schema import (OUTPUT, RESULTS, RESULT_NAMES, MODE_NAMES, TERMINAL_REASONS, GOAL_FIELDS, TRACE_FIELDS)
from g1_nav.evaluation.metrics import (log_failure_clue, goal_end_reason, navigation_setup, report_setup, add_failure_evidence, session_name, GroundTruthSamples, mean_pose, number, validate_arrival_result, command_snapshot, control_diagnostics_summary, navigation_fault, stamp_seconds, heading, angle_distance, digest, ObservationFreshness, Metrics, load_csv, context_from_report, session_sort_key, report_speed_trend, report_arrival_values)
from g1_nav.evaluation.report import (basic_report, build_report)
from g1_nav.evaluation.recording import (SessionWriter, LoadGauge, simulation_alignment, session_context, record, main)

if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        raise SystemExit('导航评价失败（不控制导航）：'+str(error))
