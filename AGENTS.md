# ArtiAgent

Run `python main.py --help` at the repository root in the artiagent environment. Use [the run guide](generation/README.md). Preserve user models, original inputs and experiment outputs. Use independent workspaces for comparisons.

For development, keep native Blender execution in modeling, geometry-aware synthesis in synthesis (C1), independent checks in verification (C2), and counterexample-guided revisions in optimization (C3). Session permissions, frozen inputs, dispatch and audit belong to generation. Run `python -m unittest discover -s test -v` after changes. Report skipped external checks.

For object generation, conversion, repair and benchmarks default to restricted generation. Read skills/modeling.md. For physical designs also read skills/mechanism_design.md, skills/fabrication.md and skills/optimization.md. Consult the four skills/references guides on demand through manual(reference=...) in fabrication sessions. Use only assigned tools and design fields. Never author helper programs, replacement checkers or exporters. Do not inspect unrelated outputs, install dependencies, relax checks or edit frozen inputs. Report missing operations, failures and unknowns.

For formal runs the host starts a separate restricted client via generate. Label development runs separately. Keep the host-selected source, limits and installation regions fixed between methods. Never equate prescribed motion with contact-driven stability.

## Report research progress

In every ArtiAgent update and final report, identify the relevant contribution by number, evidence and open questions. Cover all three in project overviews.

1. Joint-aware Physical Mechanism Synthesis measures existing geometry and uses design guidance to inform local changes.
2. Physical Constraint Verification covers prescribed motion, bounded unintended motion and connector retention. Distinguish counterexample lower bounds, certified upper bounds, unresolved cases and physical measurements.
3. Counterexample-guided Optimization uses violating paths to refine local geometry. Report which prior checks still pass, which counterexamples replay and whether new ones were found.
