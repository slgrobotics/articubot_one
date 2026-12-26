#!/usr/bin/env bash

# Created by OpenAI GPT-6 (Codex). This code was generated
# by AI and likely has not been reviewed by a human.
#
# Combine the patrol scripts' MCP capability descriptions into one YAML document.
#
# From the repository root, run:
#   ./scripts/mcp_yaml_generator.sh > patrol_mcp.yaml
#
# The generator uses Python 3 and PyYAML. It invokes the listed patrol scripts
# with --mcp-describe. Add a script to exposed_scripts to include its tools.
# Describe mode needs no running robot, simulator, or ROS graph.
# Success writes a single mcp list to stdout, with each tool's executable.
# Diagnostics go to stderr. A failed export produces no partial YAML.

set -euo pipefail
if (( $# != 0 )); then
    printf 'Usage: %s\n' "$0" >&2
    exit 2
fi

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
printf 'MCP YAML generator: scripts_dir=%s\n' "$scripts_dir" >&2

# This list determines which scripts contribute tools to the catalogue.
exposed_scripts=(
    patrol_arm_operation.py
    patrol_rotate_at_stop.py
    patrol_say_at_stop.py
    patrol_wait_at_stop.py
)

python3 - "$scripts_dir" "${exposed_scripts[@]}" <<'PY'
from pathlib import Path
import subprocess
import sys

import yaml


def main():
    directory = Path(sys.argv[1])
    scripts = [directory / name for name in sys.argv[2:]]
    if not scripts:
        raise ValueError('No scripts listed in exposed_scripts')

    tools = []
    seen = set()
    for script in scripts:
        output = subprocess.check_output(
            [sys.executable, str(script), '--mcp-describe'], text=True)
        document = yaml.safe_load(output)
        entries = document.get('mcp') if isinstance(document, dict) else None
        if not isinstance(entries, list) or not entries:
            raise ValueError(f'{script.name} did not export a nonempty mcp list')

        for entry in entries:
            if (not isinstance(entry, dict) or not isinstance(entry.get('tool'), str)
                    or not entry['tool'].strip() or not isinstance(entry.get('description'), str)
                    or not isinstance(entry.get('parameters'), dict)):
                raise ValueError(f'{script.name} exported an invalid tool definition')
            name = entry['tool']
            if name in seen:
                raise ValueError(f'Duplicate MCP tool {name!r} in {script.name}')
            seen.add(name)
            tools.append({
                'tool': name,
                'description': entry['description'],
                'executable': f'articubot_one {script.name}',
                **{key: value for key, value in entry.items()
                   if key not in ('tool', 'description', 'executable')},
            })

    yaml.safe_dump({'mcp': tools}, sys.stdout, sort_keys=False, allow_unicode=True)


try:
    main()
except (OSError, ValueError, subprocess.CalledProcessError, yaml.YAMLError) as error:
    sys.exit(f'MCP YAML generator: {error}')
PY
