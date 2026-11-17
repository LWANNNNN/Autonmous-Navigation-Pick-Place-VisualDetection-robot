"""Reproducible offline acceptance report; never connects to hardware."""
import argparse
import ast
from datetime import datetime, timezone
import hashlib
import io
import json
from pathlib import Path
import platform
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    files = [*ROOT.glob('pick_place/*.py'), *ROOT.glob('tests/*.py'), *ROOT.glob('scripts/*.py'),
             *ROOT.glob('launch/*.py'), ROOT/'setup.py']
    for path in files:
        ast.parse(path.read_text(encoding='utf-8'), filename=str(path), feature_version=(3, 10))
    stream = io.StringIO()
    result = unittest.TextTestRunner(stream=stream, verbosity=2).run(unittest.defaultTestLoader.discover(str(ROOT/'tests')))
    (output/'unit-tests.txt').write_text(stream.getvalue(), encoding='utf-8')
    commands = [
        ('scenarios', [sys.executable, '-B', '-m', 'pick_place.offline', '--scenario', 'all', '--output', str(output/'scenarios.json')]),
        ('perception', [sys.executable, '-B', '-m', 'pick_place.perception_demo', '--output-dir', str(output/'perception')]),
        ('template_gate', [sys.executable, '-B', '-m', 'pick_place.configuration', str(ROOT/'configs/robot.template.json'), '--execution-check']),
    ]
    checks = {}
    for name, command in commands:
        completed = subprocess.run(command, cwd=ROOT, text=True, capture_output=True, timeout=60)
        (output/f'{name}.txt').write_text(completed.stdout+completed.stderr, encoding='utf-8')
        checks[name] = {'returncode': completed.returncode,
                        'passed': completed.returncode == (1 if name == 'template_gate' else 0)}
        if name == 'template_gate':
            checks[name]['passed'] &= 'UNFILLED_CONFIGURATION' in completed.stdout
    import cv2
    import numpy as np
    tracked = [*files, *ROOT.glob('configs/*.json'), ROOT/'requirements.txt', ROOT/'package.xml', ROOT/'setup.cfg']
    summary = {
        'created_at_utc': datetime.now(timezone.utc).isoformat(),
        'scope': 'offline software validation; no robot, dynamics, or real ROS middleware',
        'physical_validation': False, 'ros_middleware_validation': False,
        'python': platform.python_version(), 'platform': platform.platform(),
        'versions': {'numpy': np.__version__, 'opencv': cv2.__version__},
        'python_3_10_syntax_checked': len(files),
        'unit_tests': {'run': result.testsRun, 'failures': len(result.failures), 'errors': len(result.errors), 'skipped': len(result.skipped)},
        'checks': checks,
        'source_sha256': {str(path.relative_to(ROOT)).replace('\\', '/'): hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(tracked)},
        'passed': result.wasSuccessful() and all(item['passed'] for item in checks.values()),
    }
    (output/'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(f"Offline validation passed={summary['passed']}; unit tests={result.testsRun}; report={output/'summary.json'}")
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
