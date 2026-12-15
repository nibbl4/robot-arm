## 12. Working rules

### Code

- A single repository, and the `main` branch always works
- Every piece of work is merged on its own branch with a PR. There is no second person to review; instead nothing is merged without green CI (§11)
- `print` is not used; structured logs are written (timestamp, process id, event kind, data)
- There are no numeric constants in code, all of them are in settings files
- When a new interface implementation is added, the existing interface is not changed
- Tests run fast with `pytest -m "not heavy"` (440 tests, 11.3 s); the full suite is 577 tests, 64.5 s
- `ruff check .` is a CI gate and runs before the tests

Where the log lives (phase 18 PR 6f). `logs/<date>.log` is a single file per day, in the repository root and in .gitignore. The window and the measurement process write to the same file; which line belongs to whom is read from the `pid=` field on the line. The retention time is `config/cell.yaml` → `log.file.retention_days` (30 days), and files past it are deleted at start up.

When looking at a fault in the field the order is: open `logs/<that day>.log`, search for `hole_filtering` lines (they say, one line per frame, at which gate the hole candidates were eliminated), then look at the `teaching_*` and `measurement_*` events. Every line has the form `key=value`, so a number can be pulled out with `grep -o`.

Logging is set up in a separate process. A process born with `multiprocessing` "spawn" does not inherit the logging state of the main process: the root logger has no handler, Python's `lastResort` takes over, and INFO/DEBUG are never printed. Anyone who writes a new child process has to call `log.setup(...)` on the first line.

### Regular review

The counterpart of a meeting with one person. Once a week, 30 minutes, a fixed day, and in writing, because what is said to oneself leaves no record:

- What finished last week, what is there this week, where it got stuck
- The status column of §10 is updated
- If a stuck job takes more than three days, the approach is changed: a fourth day on the same path means the question that nobody in a team asked

### Recording

- At the end of every phase a video is shot (a phone is enough)
- Every measurement is written into a table
- How many hours were spent in every phase is recorded: this will be the pricing basis of a second offer, and the real multiplier of the full time assumption in §10 will come from here
- A check run is made when making a comparison. A difference from a single run may be noise even if it looks backed by numbers; it happened twice in §3

### Definition: when a job counts as done

1. The acceptance test passed
2. The settings files were updated
3. Its documentation was written
4. It entered the repository and works on `main`
5. It ran on a clean clone and in CI; "it works for me" does not count as done

---

