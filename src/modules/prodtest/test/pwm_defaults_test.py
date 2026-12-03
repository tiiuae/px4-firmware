"""Exercise the real build-time extractor, including invalid source changes."""
import importlib.util
from pathlib import Path
import tempfile
import sys

import yaml

sys.dont_write_bytecode = True

source = Path(__file__).resolve().parents[1] / "generate_pwm_defaults.py"
spec = importlib.util.spec_from_file_location("pwm_defaults", source)
generator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generator)

with tempfile.TemporaryDirectory() as directory:
    fixture = Path(directory) / "module.yaml"
    output = Path(directory) / "pwm_defaults.hpp"
    actual = source.parents[2] / "drivers/pwm_out/module.yaml"
    generator.generate(actual, output)
    assert "PwmDefaultRateHz = 400;" in output.read_text()
    for rate in [50, 200, 400, 500, 1000, -1, 0, True, "400", 400.5]:
        fixture.write_text(yaml.safe_dump({"actuator_output": {"output_groups": [
            {"generator": "pwm", "pwm_timer_param": {"default": rate}}
        ]}}))
        if type(rate) is int and rate > 0:
            generator.generate(fixture, output)
            assert f"PwmDefaultRateHz = {rate};" in output.read_text()
        else:
            try:
                generator.generate(fixture, output)
            except ValueError:
                pass
            else:
                raise AssertionError(f"Accepted invalid rate: {rate}")
    fixture.write_text("actuator_output: {output_groups: []}\n")
    try:
        generator.generate(fixture, output)
    except ValueError:
        pass
    else:
        raise AssertionError("Accepted missing PWM group")
print("PWM default extraction and invalid-mode/rate rejection passed")
