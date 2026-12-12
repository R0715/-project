"""R08-FT course car profile. Optional argument --toolchain /path/to/bin."""
import subprocess
import sys
from pathlib import Path

if __name__ == "__main__":
    subprocess.run([sys.executable, str(Path(__file__).with_name("build.py")),
                    "--pinout", "r08-ft", "--ch1", "left", "--with-avoidance",
                    "--sample-ms", "5", "--loss-confirm-ms", "40",
                    "--loss-probe-ms", "3000", "--loss-wait-ms", "3000",
                    "--encoder-left-counts", "869", "--encoder-right-counts", "876",
                    "--encoder-left-sign=1", "--encoder-right-sign=-1", *sys.argv[1:]],
                   check=True)
