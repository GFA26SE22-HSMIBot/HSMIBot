"""One-shot clean-air R0 capture. Run after heaters have warmed (see warmup_seconds).

Usage:
  python -m robot_agent.mq_gas.calibrate_cli --config /etc/hsmibot/mq_calibration.json \\
      --mq2-adc 95 --mq135-adc 120
"""

from __future__ import annotations

import argparse
import json
import sys

from robot_agent.mq_gas.convert import MqConverter, load_config_file, save_r0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Calibrate MQ R0 from clean-air ADC samples')
    parser.add_argument('--config', required=True, help='Path to mq_calibration.json')
    parser.add_argument('--mq2-adc', type=int, help='MQ-2 analogRead in clean air')
    parser.add_argument('--mq135-adc', type=int, help='MQ-135 analogRead in clean air')
    args = parser.parse_args(argv)
    if args.mq2_adc is None and args.mq135_adc is None:
        parser.error('provide --mq2-adc and/or --mq135-adc')
    converter = MqConverter(load_config_file(args.config))
    mq2_r0 = mq135_r0 = None
    if args.mq2_adc is not None:
        mq2_r0 = converter.calibrate_clean_air('mq2', args.mq2_adc)
        print(f'mq2 r0_ohm={mq2_r0:.2f}')
    if args.mq135_adc is not None:
        mq135_r0 = converter.calibrate_clean_air('mq135', args.mq135_adc)
        print(f'mq135 r0_ohm={mq135_r0:.2f}')
    save_r0(args.config, mq2_r0=mq2_r0, mq135_r0=mq135_r0)
    print(json.dumps({'saved': args.config, 'mq2_r0': mq2_r0, 'mq135_r0': mq135_r0}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
