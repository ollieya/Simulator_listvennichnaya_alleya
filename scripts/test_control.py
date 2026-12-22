#!/usr/bin/env python3
"""Run the existing control-core tests using the model's actual YAML geometry."""
import os
from pathlib import Path
import subprocess
import yaml

repo = Path(__file__).resolve().parents[1]
workspace = Path(os.environ.get('SIMULATOR_WS', str(Path.home()/'listvennichnaya_ws')))
config = yaml.safe_load((repo/'src/vehicle_description/config/shuttle.yaml').read_text())
keys = ['wheelbase', 'front_track', 'rear_track', 'wheel_radius', 'steering_limit', 'steering_rate']
subprocess.run([str(workspace/'devel/lib/vehicle_control/control_core_test')]+
               [str(config[key]) for key in keys], check=True)
