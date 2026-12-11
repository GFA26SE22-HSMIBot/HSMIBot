"""One-shot R0 calibration from representative ADC values.

Run after heaters have warmed (see warmup_seconds in the config).

Usage:
  python3 -m robot_agent.mq_gas.calibrate_cli \\
      --config ~/.config/hsmibot/mq_calibration.json \\
      --mq2-adc ADC --mq135-adc ADC --mq135-reference-ppm MEASURED_PPM
"""

from __future__ import annotations

import argparse
import json
import sys

from robot_agent.mq_gas.convert import MqConverter, load_config_file, save_r0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description='Calibrate MQ R0 from reference ADC samples and persist to JSON')
    parser.add_argument('--config', required=True, help='Path to mq_calibration.json')
    parser.add_argument('--mq2-adc', type=int, help='MQ-2 analogRead in clean air')
    parser.add_argument('--mq135-adc', type=int, help='MQ-135 ADC at the reference condition')
    parser.add_argument('--mq135-reference-ppm', type=float,
                        help='CO2 ppm measured alongside --mq135-adc by a reference meter')
    args = parser.parse_args(argv)
    if args.mq2_adc is None and args.mq135_adc is None:
        parser.error('provide --mq2-adc and/or --mq135-adc')
    if args.mq135_reference_ppm is not None and args.mq135_adc is None:
        parser.error('--mq135-reference-ppm requires --mq135-adc')

    try:
        config = load_config_file(args.config)
    except FileNotFoundError:
        print(f'config missing; seeding template at {args.config}', file=sys.stderr)
        save_r0(args.config)
        config = load_config_file(args.config)
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        print(f'failed to load config: {exc}', file=sys.stderr)
        return 2

    if config.vref_volts is None or config.vcc_volts is None:
        print('vref_volts and vcc_volts are required before calibration', file=sys.stderr)
        return 4

    converter = MqConverter(config)
    mq2_r0 = mq135_r0 = None
    try:
        if args.mq2_adc is not None:
            if config.mq2.rl_ohm is None:
                print('mq2.rl_ohm required', file=sys.stderr)
                return 4
            mq2_r0 = converter.calibrate_clean_air('mq2', args.mq2_adc)
            print(f'mq2 r0_ohm={mq2_r0:.2f} (from ADC {args.mq2_adc})')
        if args.mq135_adc is not None:
            if config.mq135.rl_ohm is None:
                print('mq135.rl_ohm required', file=sys.stderr)
                return 4
            if args.mq135_reference_ppm is None:
                mq135_r0 = converter.calibrate_clean_air('mq135', args.mq135_adc)
            else:
                mq135_r0 = converter.calibrate_co2_reference(args.mq135_adc, args.mq135_reference_ppm)
            print(f'mq135 r0_ohm={mq135_r0:.2f} (from ADC {args.mq135_adc})')
    except RuntimeError as exc:
        print(f'calibration failed: {exc}', file=sys.stderr)
        return 5

    save_r0(args.config, mq2_r0=mq2_r0, mq135_r0=mq135_r0,
            mq135_reference_ppm=args.mq135_reference_ppm)
    print(json.dumps({
        'saved': args.config,
        'mq2_r0': mq2_r0,
        'mq135_r0': mq135_r0,
        'note': 'Restart environment_monitor (or hsmibot-robot) to load persisted R0',
    }))
    return 0


if __name__ == '__main__':
    sys.exit(main())
