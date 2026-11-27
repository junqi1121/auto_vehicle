#!/usr/bin/env python3
"""Plot an RB-throttle recording; tail statistics do not imply steady speed."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages


def read_csv(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def number(row, key):
    try:
        value = float(row[key])
        return value if math.isfinite(value) else math.nan
    except (KeyError, ValueError, TypeError):
        return math.nan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    session = args.session.resolve()
    project = Path(__file__).resolve().parents[4]
    session.relative_to(project)  # Keep generated reports inside this project.
    rows = read_csv(session/'samples.csv')
    segments = read_csv(session/'segments.csv')
    if not rows:
        parser.error('No samples in this recording')
    elapsed = [number(row, 'elapsed_s') for row in rows]
    plt.rcParams.update({'axes.grid': True, 'grid.alpha': .25})
    report = session/'calibration_report.pdf'
    with PdfPages(report) as pdf:
        fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
        for field, label in [('command_percent', 'Raw command'),
                             ('final_throttle_percent', 'Final Arduino command')]:
            axes[0].plot(elapsed, [number(r, field) for r in rows], label=label)
        axes[0].set_ylabel('Throttle / brake (%)')
        axes[0].legend()
        axes[1].plot(elapsed, [number(r, 'speed_mps') if number(r, 'odom_age_s') <= .5
                              else math.nan for r in rows], label='/odom magnitude')
        axes[1].plot(elapsed, [number(r, 'can_speed_mps') if number(r, 'can_mps_age_s') <= .5
                              else math.nan for r in rows], alpha=.6, label='CAN m/s')
        axes[1].set_ylabel('Speed (m/s)')
        axes[1].legend()
        axes[2].plot(elapsed, [number(r, 'steering_deg') for r in rows])
        axes[2].set_ylabel('Steering (degrees)')
        axes[2].set_xlabel('Seconds since first RB press')
        fig.suptitle(session.name)
        fig.tight_layout()
        pdf.savefig(fig)
        plt.close(fig)
        for offset in range(0, len(segments), 24):
            fig, ax = plt.subplots(figsize=(12, 8))
            ax.axis('off')
            columns = [('segment_id', 'Hold'), ('throttle_percent', 'Throttle %'),
                ('hold_duration_s', 'Seconds'), ('tail_mean_mps', 'Tail m/s'),
                ('tail_std_mps', 'Tail std'), ('tail_slope_mps2', 'Tail slope'),
                ('end_reason', 'End reason')]
            cells = []
            for row in segments[offset:offset+24]:
                cells.append([format(number(row, key), '.3g') if key not in
                    ('segment_id', 'end_reason') else row[key] for key, _ in columns])
            table = ax.table(cellText=cells, colLabels=[label for _, label in columns],
                             loc='center', cellLoc='center')
            table.auto_set_font_size(False)
            table.set_fontsize(9)
            table.scale(1, 1.4)
            ax.set_title('Final 5 seconds per hold: inspect slope and trace before calling it steady')
            pdf.savefig(fig)
            plt.close(fig)
    print(report)


if __name__ == '__main__':
    main()
