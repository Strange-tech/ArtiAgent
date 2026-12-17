# ArtiAgent

Run `python main.py --help` at the repository root in the artiagent environment. Use [the run guide](generation/README.md). Preserve user models, original inputs and experiment outputs. Use independent workspaces for comparisons.

## Overleaf paper

Use the separate Overleaf checkout under the ArtiAgent root for the C1 and C2 paper. Its directory is named after the project ID listed in `.gitignore`. Run paper Git commands inside that directory and keep its files out of the parent ArtiAgent repository.

## Development and generation

For development, keep native Blender execution in modeling, geometry-aware synthesis in synthesis (C1), and verification and refinement in verification (C2). Keep checks independent of edits. Put proposals, comparison and revision tools in verification/refinement. Session permissions, frozen inputs, dispatch and audit belong to generation. Run `python -m unittest discover -s test -v` after changes. Report skipped external checks.

For object generation, conversion, repair and benchmarks default to restricted generation. Read skills/modeling.md. For physical designs also read skills/mechanism_design.md, skills/fabrication.md and skills/refinement.md. Consult the four skills/references guides on demand through manual(reference=...) in fabrication sessions. Use only assigned tools and design fields. Never author helper programs, replacement checkers or exporters. Do not inspect unrelated outputs, install dependencies, relax checks or edit frozen inputs. Report missing operations, failures and unknowns.

For formal runs the host starts a separate restricted client via generate. Label development runs separately. Keep the host-selected source, limits and installation regions fixed between methods. Never equate prescribed motion with contact-driven stability.

## Report research progress

Report C2 off-path deviation as replayed landmark distances in mm and end travel separately in degrees or mm. Label measured lower bounds, certified upper bounds and missing data. Do not assume a universal 1 mm limit or infer failure or a need for refinement from the magnitude alone. Only compare against a deviation limit explicitly requested for the task. Preserve requirements for intended travel, assembly and manufacturing.

In every ArtiAgent update and final report, identify the relevant contribution by number, evidence and open questions. Cover both technical contributions in project overviews.

1. Joint-aware Physical Mechanism Synthesis measures existing geometry and uses design guidance to inform local changes.
2. Counterexample-guided Verification and Refinement covers prescribed travel, unintended motion, connector retention and assembly. Distinguish counterexample lower bounds, certified upper bounds, unresolved cases and physical measurements. The agent uses replayed counterexamples to revise geometry or assembly, then requests independent verification. Report which prior checks still pass, which counterexamples replay and whether new ones were found.
