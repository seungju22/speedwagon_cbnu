#!/usr/bin/env python3
"""config 아래 yaml 들의 .json 사본을 만든다 (PyYAML 없는 컴퓨터에서 가짜 시뮬레이터를 돌리기 위해).
    python3 tools/yaml2json.py
"""
import glob
import json
import os

import yaml

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in glob.glob(os.path.join(HERE, "config", "**", "*.yaml"), recursive=True):
    with open(p, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    with open(os.path.splitext(p)[0] + ".json", "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=1)
    print("->", os.path.relpath(os.path.splitext(p)[0] + ".json", HERE))
