"""Hardware recording must not load unrelated optional policy implementations."""

import subprocess
import sys


def test_record_import_keeps_new_policy_models_lazy():
    subprocess.run(
        [
            sys.executable,
            "-c",
            "from lerobot.scripts import lerobot_record; "
            "from lerobot.policies.g05 import G05Config; "
            "from lerobot.policies.wall_oss_05 import WallOSS05Config; "
            "import sys; "
            "assert 'lerobot.policies.g05.modeling_g05' not in sys.modules; "
            "assert 'lerobot.policies.g05.processor_g05' not in sys.modules; "
            "assert 'lerobot.policies.wall_oss_05.modeling_wall_oss_05' not in sys.modules; "
            "assert 'lerobot.policies.wall_oss_05.processor_wall_oss_05' not in sys.modules",
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=60,
    )
