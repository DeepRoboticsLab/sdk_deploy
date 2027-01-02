"""Run both stock ament manifest conversions with one interpreter."""
from pathlib import Path
import runpy
import sys


def main(script, drdds, sdk, drdds_out, sdk_out):
    for source, output in ((drdds, drdds_out), (sdk, sdk_out)):
        tmp = Path(output + ".tmp")
        sys.argv = [script, source, str(tmp)]
        try:
            runpy.run_path(script, run_name="__main__")
        except SystemExit as exc:
            if exc.code:
                raise
        tmp.replace(output)


if __name__ == "__main__":
    main(*sys.argv[1:])
