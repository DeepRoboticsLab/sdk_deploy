"""Explicit workspaces/layout for reproducible validation (no implicit old build)."""
import os
from pathlib import Path
ROOT = Path(__file__).resolve().parent
WS = Path(os.environ.get('S10_VALIDATION_WORKSPACE', ROOT/'sdk_candidate')).resolve()
BASELINE = Path(os.environ.get('S10_BASELINE_WORKSPACE', ROOT/'sdk_deploy')).resolve()
BUILDER = os.environ.get('S10_VALIDATION_BUILDER', 'colcon')
assert BUILDER in ('colcon', 'combined')
OUT = Path(os.environ.get('S10_VALIDATION_OUTPUT', ROOT/'evidence/validation_v4')).resolve()
OUT.mkdir(parents=True, exist_ok=True)
BUILD = WS/'build'/('combined' if BUILDER=='combined' else 's10_sdk_deploy')
SDK_BUILD = BUILD/'s10_sdk_deploy' if BUILDER=='combined' else BUILD
DRDDS_BUILD = WS/('build/combined/drdds' if BUILDER=='combined' else 'build/drdds')
EXE = WS/'install'/('combined' if BUILDER=='combined' else 's10_sdk_deploy')/'lib/s10_sdk_deploy/rl_deploy'
DRDDS_INSTALL = WS/'install'/('combined' if BUILDER=='combined' else 'drdds')

GENERATOR = os.environ.get("S10_VALIDATION_GENERATOR", "Unix Makefiles")
BUILD_TYPE = os.environ.get("S10_VALIDATION_BUILD_TYPE", "default")

PLATFORM = os.environ.get("S10_VALIDATION_PLATFORM", "x86")
