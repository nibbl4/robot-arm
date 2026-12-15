## 11. Work areas and safeguards

There is no role table: the project is developed by a single maintainer and there is nobody to hand tasks to. In its place stands how much of each of the same six areas is finished, because with one person the area list is not a task split but a learning order.

| Area | Counterpart in this project | Status |
|---|---|---|
| Kinematics | FK/IK, calibration, measurement tools | Written and measured (phases 1, 5) |
| Image processing | Detection, model fitting, hand-eye calibration | Written and measured (phases 2, 5) |
| Integration | Interface compatibility, tests, CI | Ongoing, 326 tests (phase 4) |
| Application / operator interface | Control panel, state, intervention, session routine | ☑ Finished 2026-09-06, `app/panel.py` (phase 11) |
| Mechanics | Ready made model, printing, assembly, URDF | URDF and specification finished (phase 8); printing and assembly not started (phase 12) |
| Electronics | Board, wiring, power, safety chain | Not started (phase 13) |
| Embedded | MCU firmware, motion control, protocol | Not started (phase 14) |

The order is no accident, it is the order of §10: the finished ones are the software on both sides of the hardware independence boundary, the unstarted ones are the hardware side. The one row in between is the operator interface, which is in the diagram of §4 and was half done in the code.

### Three things a team provides and what replaces them

| What a team has | What is missing | What replaces it |
|---|---|---|
| A second pair of eyes looks at the PR | An independent mind catching mistakes | CI + regression tests; the rule of running on a clean clone (§14, 2026-09-04) |
| A third machine refutes "it works for me" | Environment blindness | CI runs on Ubuntu. Passing locally does not count as evidence; the camera freeze was caught exactly this way |
| A weekly meeting asks about progress from outside | Being unable to audit oneself | At the end of every phase the measurements of §3 are run again; if a number dropped, the discussion is over |

These substitutes are not equivalent. CI catches a bug and does not catch a wrong interpretation. So far two numbers in §3 were interpreted wrongly, and they were refuted only when a check run was made. In a team it was more likely that someone would ask. The countermeasure was turned into a rule: run a check run when making a comparison (§12).

The decisions ledger (§14) and the regression tests take the place of knowledge transfer inside a team: a person who does not remember their own decision three months later is no different from a new team member. Everything that is learned is carried into the document and into tests; `main` always works, every decision stands with its reasoning in the ledger and every number can be reproduced.

---

