#!/bin/bash
set -eu
cd "$(dirname "$0")"
python_bin=${PYTHON:-.venv/bin/python}
"$python_bin" generate.py
exec "$python_bin" build.py
