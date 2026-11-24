#!/usr/bin/env python3
import re
import sys
from pathlib import Path


WS_ROOT = Path(__file__).resolve().parent.parent.parent
TEST_INFRA = WS_ROOT / "TEST_INFRA.md"
TESTS_E2E = WS_ROOT / "tests_e2e"


def expected_ids():
    ids = []
    for tier in (1, 2):
        for feat in range(1, 18):
            for num in range(1, 6):
                ids.append(f"T{tier}-F{feat:02d}-{num:02d}")
    for idx in range(1, 21):
        ids.append(f"E2E-T3-{idx:02d}")
    for idx in range(1, 10):
        ids.append(f"E2E-T4-{idx:02d}")
    return ids


def collect_test_sources():
    chunks = []
    for ext in ("*.cpp", "*.hpp", "*.py"):
        for path in TESTS_E2E.rglob(ext):
            if ".build" in path.parts or ".results" in path.parts or path.name == "verify_inventory.py":
                continue
            chunks.append(path.read_text(encoding="utf-8"))
    return "\n".join(chunks)


def main():
    exp = expected_ids()
    assert len(exp) == 199 and len(set(exp)) == 199

    infra_text = TEST_INFRA.read_text(encoding="utf-8")
    src_text = collect_test_sources()
    # Normalize underscore variants like T1_F02_01 or E2E_T3_01 in C++/Python identifiers
    src_norm = src_text.replace("_", "-")

    missing_infra = [cid for cid in exp if cid not in infra_text]
    missing_tests = [cid for cid in exp if cid not in src_text and cid not in src_norm]

    print(f"Expected total case IDs: {len(exp)} (85 T1 + 85 T2 + 20 T3 + 9 T4)")
    print(f"Present in TEST_INFRA.md: {len(exp) - len(missing_infra)}/{len(exp)}")
    print(f"Implemented in tests_e2e/: {len(exp) - len(missing_tests)}/{len(exp)}")

    if missing_infra or missing_tests:
        if missing_infra:
            print("Missing in TEST_INFRA.md:", missing_infra)
        if missing_tests:
            print("Missing in tests_e2e/:", missing_tests)
        return 1
    print("SUCCESS: All 199 E2E case IDs verified in TEST_INFRA.md and tests_e2e/.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
