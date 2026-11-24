# Easy-statemachine Opaque-Box E2E Test Suite (`tests_e2e/`)

This directory contains the isolated opaque-box E2E test suite covering features **F1–F17** across **Tiers 1–4** (**199 total cases**: 85 Tier 1 + 85 Tier 2 + 20 Tier 3 + 9 Tier 4).

`COLCON_IGNORE` prevents `colcon build` / `colcon test` in the workspace root from discovering packages under `tests_e2e/`.

## Quick Commands

```bash
# Run Core + IDL (F1-F11) E2E tests now (before M4/M5/M6 land)
./tests_e2e/run_e2e.sh --scope core-idl --tier all

# Run the full E2E suite (M7 acceptance; fails if easy_sm_ros or easy_sm_examples are missing)
./tests_e2e/run_e2e.sh --scope full --tier all

# Run a specific tier
./tests_e2e/run_e2e.sh --tier 1
./tests_e2e/run_e2e.sh --tier 3 --scope core-idl

# Verify all 199 case IDs are present and mapped
python3 tests_e2e/audit/verify_inventory.py
```

## Outputs
- JUnit XML reports: `tests_e2e/.results/*.xml`
- JSON summary report: `tests_e2e/.results/summary.json` (or custom path via `--report-json`)
