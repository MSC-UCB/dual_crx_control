"""Run artifact directories: <package>/runs/<YYYYmmdd_HHMMSS>_<label>/.

Every script that saves recordings, plots, reports or logs creates one directory
per run with new_run_dir(). Names start with the local start time, so sorting by
name sorts by time. runs/ is git-ignored.

The root is the source package's runs/ directory, found through the symlink
install like config/initial_pose.yaml. DUAL_CRX_RUNS_DIR overrides it; without a
source checkout (plain install) the fallback is ./runs in the working directory.
"""

from datetime import datetime
import os
from pathlib import Path
import re

RUNS_DIR_ENV = 'DUAL_CRX_RUNS_DIR'
TIME_FORMAT = '%Y%m%d_%H%M%S'


def runs_root():
    override = os.environ.get(RUNS_DIR_ENV)
    if override:
        return Path(override).expanduser().resolve()
    package = Path(__file__).resolve().parents[2]
    if (package / 'package.xml').is_file():
        return package / 'runs'
    return Path.cwd() / 'runs'


def new_run_dir(label, parent=None, now=None):
    """Create and return <parent or runs root>/<YYYYmmdd_HHMMSS>_<label>.

    A second run with the same label in the same second gets a _2, _3 ... suffix.
    """
    label = re.sub(r'[^A-Za-z0-9_.-]+', '_', str(label)).strip('_.') or 'run'
    parent = runs_root() if parent in (None, '') else Path(parent).expanduser().resolve()
    parent.mkdir(parents=True, exist_ok=True)
    base = f'{(now or datetime.now()).strftime(TIME_FORMAT)}_{label}'
    suffix = 1
    while True:
        path = parent / (base if suffix == 1 else f'{base}_{suffix}')
        try:
            path.mkdir()
            return path
        except FileExistsError:
            suffix += 1
