#!/usr/bin/env python3
"""Extract the normal PWM driver's default rate without runtime parameters."""

import argparse
from pathlib import Path

import yaml


def generate(source, destination):
    groups = yaml.safe_load(Path(source).read_text())["actuator_output"]["output_groups"]
    rates = [group["pwm_timer_param"]["default"] for group in groups if group.get("generator") == "pwm"]
    # Pulse-width and timer-capacity constraints belong to the hardware adapter's
    # compile-time checks, which use the shared PwmMaxPulseUs limit.
    if len(rates) != 1 or type(rates[0]) is not int or rates[0] <= 0:
        raise ValueError("Expected one positive integer PWM default rate")
    Path(destination).write_text(
        "// Generated from pwm_out/module.yaml. Do not edit.\n"
        "#pragma once\n"
        f"namespace prodtest {{ constexpr unsigned PwmDefaultRateHz = {rates[0]}; }}\n"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("destination")
    args = parser.parse_args()
    generate(args.source, args.destination)
