"""Select the predeclared right-turn policy and forward the flight arguments."""
import argparse
import os
import sys
from pathlib import Path

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', required=True, choices=['baseline', 'adaptive'])
    args, rest = parser.parse_known_args()
    script = Path(__file__).with_name('run_' + args.mode + '.py')
    os.execv(sys.executable, [sys.executable, str(script)] + rest)
