# Engineering rules for this repository

1. `hangarscan/autonomy` must never import `hangarscan/sim` or open any mesh other than the hangar STL. `tests/test_boundary.py` enforces this; keep it passing.
2. Sensor and platform values live in `config/`. Every perception sensor needs a datasheet link and the reason for any value worse than the datasheet.
3. New code gets production-grade module and function docstrings.
4. Every change gets a dated line in the README change log in the same commit.
5. Results quoted in the README, the BOM write-up and `docs/` must come from a run in `runs/` (report.json).
