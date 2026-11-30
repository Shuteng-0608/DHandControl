#!/usr/bin/env python3
"""Plot intent, palm arches and mechanism angles from saved MH6 data.

Run with the mh6 environment; no AVP, serial, Mapping or Solver is constructed:
    python DHandControl/scripts/mh6_plot_paper_figure.py

By default, plot the original 3 x 3 paper figure from offline signals.npz files.
Pass --runtime-logs LOG.jsonl [LOG.jsonl ...] for one 3 x 1 PNG per command log.
Offline paper output includes PNG, PDF/SVG vectors and a JSON provenance record.
The lower row uses MODEL alpha2, not the sign-reversed solve_arpha API value.
No extra filtering, decimation, interpolation, or time normalization is applied.
Missing angle values remain gaps; they are never filled with zero/previous values.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, fontManager
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator, MultipleLocator
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
# 修改这两项可更换默认输入目录和输出文件名；也可通过命令行参数指定。
DEFAULT_DATA_DIR = ROOT / 'results/stw_replay_20261112_01'
DEFAULT_OUTPUT_PREFIX = ROOT / 'results/paper_figures/stw_20261112/intent_fold_angles_3x3'
DEFAULT_RUNTIME_OUTPUT_DIR = ROOT / 'results/paper_figures/live_single'

# 列顺序：握拳、四指对指、三指捏取。
DATASETS = ('grasp_stw_01', 'opposition_stw_01', 'tripod_stw_01')
ROW_FIELDS = (
    ('intent_G', 'intent_O', 'intent_P'),
    ('h_filtered', 'v_filtered', 'r_filtered'),
    ('alpha1_deg', 'alpha2_deg', 'alpha3_deg'),
)
COLORS = ('#0072B2', '#D55E00', '#009E73')
HEIGHT_RATIO = .72
SINGLE_HEIGHT_RATIO = 1.05
CHINESE_FONTS = ('Noto Serif CJK SC', 'Source Han Serif SC', 'SimSun', 'Microsoft YaHei', 'SimHei')
TEXT = {
    'en': {
        'titles': ('Power grasp', 'Thumb–finger opposition', 'Tripod pinch'),
        'ylabels': ('Intent strength', 'Normalized palm arches', 'Mechanism angle (°)'),
        'xlabel': 'Time (s)',
        'legends': (
            (r'$G$: Power grasp', r'$O$: Finger opposition', r'$P$: Thumb participation'),
            ('Distal transverse', 'Longitudinal', 'Oblique'),
            (r'$\alpha_1$', r'$\alpha_2$', r'$\alpha_3$'),
        ),
    },
    'zh': {
        'titles': ('握拳', '四指对指', '三指捏取'),
        'ylabels': ('意图强度', '归一化手掌运动量', '机构角度 (°)'),
        'xlabel': '时间 (s)',
        'legends': (
            (r'$G$：握拳', r'$O$：逐指对指', r'$P$：拇指参与'),
            ('Distal transverse', 'Longitudinal', 'Oblique'),
            (r'$\alpha_1$', r'$\alpha_2$', r'$\alpha_3$'),
        ),
    },
}


def load_signals(path: Path) -> dict[str, np.ndarray]:
    required = ('time_s', *(key for row in ROW_FIELDS for key in row))
    with np.load(path, allow_pickle=False) as source:
        missing = set(required) - set(source.files)
        if missing:
            raise ValueError(f'{path.name}: missing fields {sorted(missing)}')
        arrays = {key: np.asarray(source[key], dtype=float).copy() for key in required}
    return validate_signals(path, arrays)


def validate_signals(path: Path, arrays: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    time = arrays['time_s']
    if time.ndim != 1 or len(time) < 2 or not np.all(np.isfinite(time)):
        raise ValueError(f'{path.name}: time_s must be a finite 1-D array with >=2 frames')
    if np.any(np.diff(time) <= 0):
        raise ValueError(f'{path.name}: time_s must be strictly increasing')
    for key, value in arrays.items():
        if value.shape != time.shape:
            raise ValueError(f'{path.name}: {key} does not align with time_s')
        if key in ROW_FIELDS[0] + ROW_FIELDS[1]:
            if not np.all(np.isfinite(value)) or np.any(value < -1e-9) or np.any(value > 1+1e-9):
                raise ValueError(f'{path.name}: {key} must stay in [0,1]')
        elif key.endswith('_deg'):
            if np.any(np.isinf(value)):
                raise ValueError(f'{path.name}: {key} contains infinite angles')
            missing_count = int(np.count_nonzero(np.isnan(value)))
            if missing_count:
                print(f'WARNING: {path.name}: {key} has {missing_count} missing values; plot gaps.', file=sys.stderr)
    return arrays


def load_runtime_signals(path: Path) -> dict[str, np.ndarray]:
    fields = ('time_s', *(key for row in ROW_FIELDS for key in row))
    samples = {key: [] for key in fields}
    with path.open(encoding='utf-8') as source:
        for line_number, line in enumerate(source, 1):
            try:
                frame = json.loads(line)
                intent = frame['raw_mapping']['grasp_intent']
                solver = frame['solver']
                arches = solver['semantic_input']
                palm = frame['control']['palm']
                index = palm['selected_candidate_index']
                alpha1 = alpha2 = alpha3 = np.nan
                if index is not None:
                    if solver['angle_order'] != ['arpha2', 'arpha3', 'theta1'] or solver['motor_order'] != [1, 2, 3]:
                        raise ValueError('unexpected solver angle or physical motor order')
                    candidate = solver['candidates'][index]
                    if candidate != palm['requested_motor']:
                        raise ValueError('selected solver candidate does not match palm request')
                    alpha2, alpha3, _ = solver['used_angles']
                    # Invert the Solver's alpha1 motor calibration using the
                    # four-decimal M3 candidate, before integer rounding.
                    alpha1 = (candidate[2] - 500.0) * (23.6 / 99.0)
                values = (frame['timestamp'], intent['power_grasp'], intent['opposition_cross'],
                          intent['thumb_participation'], arches['vertical'], arches['lateral'],
                          arches['thumb_rotation_command'], alpha1, alpha2, alpha3)
                for key, value in zip(fields, values):
                    samples[key].append(value)
            except (IndexError, KeyError, TypeError, ValueError) as exc:
                raise ValueError(f'{path.name}:{line_number}: {exc}') from exc
    data = {key: np.asarray(values, dtype=float) for key, values in samples.items()}
    validate_signals(path, data)
    data['time_s'] -= data['time_s'][0]
    return data


def configure_style(language: str, font_size: float) -> None:
    available = {font.name for font in fontManager.ttflist}
    if language == 'zh':
        chosen = next((font for font in CHINESE_FONTS if font in available), None)
        if chosen is None:
            raise ValueError('Chinese font missing: install Noto Serif CJK SC or use --language en')
    else:
        fonts = ('Times New Roman', 'Liberation Serif', 'STIXGeneral', 'DejaVu Serif')
        chosen = next(font for font in fonts if font in available)
    plt.rcParams.update({
        'font.family': chosen,
        'font.size': font_size,
        'mathtext.fontset': 'stix',
        'axes.titlesize': font_size+1,
        'axes.labelsize': font_size,
        'xtick.labelsize': font_size-0.5,
        'ytick.labelsize': font_size-0.5,
        'legend.fontsize': font_size,
        'axes.linewidth': 0.65,
        'axes.unicode_minus': True,
        'axes.spines.top': False,
        'axes.spines.right': False,
        'xtick.direction': 'out',
        'ytick.direction': 'out',
        'xtick.major.width': 0.65,
        'ytick.major.width': 0.65,
        'pdf.fonttype': 42,
        'ps.fonttype': 42,
        'svg.fonttype': 'none',
        'path.simplify': False,
        'savefig.facecolor': 'white',
    })


def mechanism_angle_limits(datasets):
    finite_angles = np.concatenate([d[key][np.isfinite(d[key])]
                                    for d in datasets for key in ROW_FIELDS[2]])
    if not len(finite_angles):
        raise ValueError('No finite mechanism angles to plot')
    # Shared angle scale preserves magnitude comparisons across all three actions.
    angle_step = 30.
    angle_low = angle_step*np.floor(min(0., float(finite_angles.min()))/angle_step)
    angle_high = angle_step*np.ceil(max(0., float(finite_angles.max()))/angle_step)
    angle_pad = max(3., .035*(angle_high-angle_low))
    return angle_low-angle_pad, angle_high+angle_pad


def make_figure(datasets, language: str, width_mm: float, font_size: float, *,
                titles=None, angle_limits=None):
    configure_style(language, font_size)
    text = TEXT[language]
    titles = text['titles'] if titles is None else titles
    num_cols = len(datasets)
    single = num_cols == 1
    height_ratio = SINGLE_HEIGHT_RATIO if single else HEIGHT_RATIO
    fig, axes = plt.subplots(3, num_cols, figsize=(width_mm/25.4, width_mm*height_ratio/25.4),
                             sharex='col', sharey='row', squeeze=False)
    fig.subplots_adjust(left=.15 if single else .105, right=.985, bottom=.095,
                        top=.87 if single else .90, wspace=.15, hspace=.28)
    angle_limits = mechanism_angle_limits(datasets) if angle_limits is None else angle_limits
    available_fonts = {font.name for font in fontManager.ttflist}
    title_font = FontProperties(family=[font for font in (*plt.rcParams['font.family'], *CHINESE_FONTS)
                                       if font in available_fonts])
    for col, data in enumerate(datasets):
        time = data['time_s']
        for row, fields in enumerate(ROW_FIELDS):
            ax = axes[row, col]
            for index, field in enumerate(fields):
                ax.plot(time, data[field], color=COLORS[index], linestyle='solid',
                        linewidth=1.4, label=text['legends'][row][index])
            ax.set_xlim(float(time[0]), float(time[-1]))
            ax.grid(axis='both', color='#d8d8d8', linewidth=.45, alpha=.65)
            ax.set_axisbelow(True)
            ax.tick_params(length=3., pad=3.)
            ax.xaxis.set_major_locator(MaxNLocator(nbins=6, min_n_ticks=4, steps=[1, 2, 2.5, 5, 10]))
            ax.text(.025, .99, f'({chr(ord("a")+num_cols*row+col)})', transform=ax.transAxes,
                    ha='left', va='top', fontsize=font_size,
                    bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=1.))
            if row < 2:
                ax.set_ylim(-.035, 1.055)
                ax.yaxis.set_major_locator(MultipleLocator(.25))
            else:
                ax.set_ylim(*angle_limits)
                ax.yaxis.set_major_locator(MultipleLocator(30.))
                ax.axhline(0, color='#999999', linewidth=.55, zorder=0)
        axes[2, col].set_xlabel(text['xlabel'])
        position = axes[0, col].get_position()
        fig.text((position.x0+position.x1)/2, .965 if single else .984, titles[col],
                 ha='center', va='top', fontsize=font_size+1.5, fontweight='bold',
                 fontproperties=title_font if single else None)
    for row, fields in enumerate(ROW_FIELDS):
        axes[row, 0].set_ylabel(text['ylabels'][row], labelpad=8.)
        handles = [Line2D([0], [0], color=COLORS[i], linestyle='solid', linewidth=1.5)
                   for i in range(len(fields))]
        top = axes[row, 0].get_position().y1
        fig.legend(handles, text['legends'][row], ncol=len(fields), frameon=False,
                   loc='lower center', bbox_to_anchor=(.5675 if single else .54, top+.012),
                   handlelength=1.7 if single else 2.1,
                   columnspacing=1.2 if single else 1.6, borderaxespad=0.)
    return fig, axes


def verify_plot_data(axes, datasets):
    for col, data in enumerate(datasets):
        for row, fields in enumerate(ROW_FIELDS):
            for line, field in zip(axes[row, col].lines, fields):
                np.testing.assert_array_equal(line.get_xdata(), data['time_s'])
                np.testing.assert_array_equal(line.get_ydata(), data[field])


def plot_runtime_logs(args) -> None:
    paths = [path.expanduser().resolve() for path in args.runtime_logs]
    if len({path.stem for path in paths}) != len(paths):
        raise ValueError('runtime logs must have distinct filenames')
    datasets = [load_runtime_signals(path) for path in paths]
    angle_limits = mechanism_angle_limits(datasets)
    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    for path, data in zip(paths, datasets):
        # Archived logs end in _YYYYMMDD_HHMMSS_microseconds. Keep the title
        # compact while keeping the timestamp in the filename for provenance.
        parts = path.stem.rsplit('_', 3)
        title = parts[0] if len(parts) == 4 and all(s.isdecimal() for s in parts[1:]) else path.stem
        fig, axes = make_figure([data], args.language, args.width_mm, args.font_size,
                                titles=[title], angle_limits=angle_limits)
        verify_plot_data(axes, [data])
        destination = output_dir / (path.stem + '.png')
        fig.savefig(destination, dpi=args.dpi, facecolor='white')
        plt.close(fig)
        print(f'{destination} ({len(data["time_s"])} frames, {data["time_s"][-1]:.2f} s)')


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--data-dir', type=Path, default=DEFAULT_DATA_DIR)
    parser.add_argument('--output-prefix', type=Path, default=DEFAULT_OUTPUT_PREFIX,
                        help='Output filename WITHOUT extension')
    parser.add_argument('--language', choices=('en', 'zh'), default='en')
    parser.add_argument('--dpi', type=int, default=600, help='PNG resolution; PDF and SVG stay vector')
    parser.add_argument('--width-mm', type=float, help='Figure width in mm (default: 240 for paper, 170 for runtime plots)')
    parser.add_argument('--font-size', type=float, default=11.5, help='Font size in points')
    parser.add_argument('--runtime-logs', nargs='+', type=Path, help='Archived MH6 command logs to plot individually')
    parser.add_argument('--output-dir', type=Path, default=DEFAULT_RUNTIME_OUTPUT_DIR, help='Folder for runtime plots')
    args = parser.parse_args(argv)
    if args.width_mm is None:
        args.width_mm = 170. if args.runtime_logs else 240.
    if args.dpi <= 0 or not np.isfinite(args.width_mm) or args.width_mm <= 0 or not np.isfinite(args.font_size) or args.font_size <= 0:
        parser.error('dpi, width-mm and font-size must be finite and positive')
    return args


def main(argv=None):
    args = parse_args(argv)
    data_dir, prefix = args.data_dir.expanduser().resolve(), args.output_prefix.expanduser().resolve()
    paths = [data_dir/(name+'.signals.npz') for name in DATASETS]
    try:
        if args.runtime_logs:
            plot_runtime_logs(args)
            return 0
        datasets = [load_signals(path) for path in paths]
        fig, axes = make_figure(datasets, args.language, args.width_mm, args.font_size)
        prefix.parent.mkdir(parents=True, exist_ok=True)
        # Verify plotted values/order against the source arrays before export.
        verify_plot_data(axes, datasets)
        for extension in ('png', 'pdf', 'svg'):
            destination = Path(str(prefix)+'.'+extension)
            fig.savefig(destination, dpi=args.dpi, facecolor='white')
            print(destination)
        plt.close(fig)
        metadata = {
            'created_at_utc': datetime.now(timezone.utc).isoformat(),
            'script': str(Path(__file__).resolve()),
            'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            'column_order': list(DATASETS), 'row_fields': [list(fields) for fields in ROW_FIELDS],
            'language': args.language, 'width_mm': args.width_mm, 'height_mm': args.width_mm*HEIGHT_RATIO,
            'font_size_pt': args.font_size, 'png_dpi': args.dpi,
            'processing': 'Original samples and timestamps; no additional smoothing, time normalization or downsampling.',
            'angles': 'Model angles in degrees: alpha1_deg, alpha2_deg (NOT alpha2_star_deg), alpha3_deg. Offline solved values, not encoder feedback.',
            'palm_motion': 'Distal transverse=h_filtered; Longitudinal=v_filtered; Oblique=r_filtered. All are normalized, filtered commands actually passed to Solver.',
            'line_style': 'solid for every curve',
            'intents': 'Original intent strengths G/O/P before output command filtering.',
            'datasets': [{
                'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                'frames': len(data['time_s']),
                'time_range_s': [float(data['time_s'][0]), float(data['time_s'][-1])],
                'missing_angle_values': {key: int(np.count_nonzero(np.isnan(data[key]))) for key in ROW_FIELDS[2]},
            } for path, data in zip(paths, datasets)],
        }
        summary = data_dir/'summary.json'
        if summary.is_file():
            provenance = json.loads(summary.read_text(encoding='utf-8'))
            metadata['replay_provenance'] = {
                key: provenance[key] for key in ('mode', 'git_commit', 'git_branch', 'filter_tau_seconds', 'files') if key in provenance
            }
        Path(str(prefix)+'.metadata.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    except (OSError, ValueError, KeyError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
