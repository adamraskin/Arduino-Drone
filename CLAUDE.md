# Arduino drone

Quadcopter: Arduino Mega flight controller and Arduino Uno radio controller. Hardware side project.

**Start with `docs/STATUS.md`**: current goals, decisions and next steps. Where it disagrees with an older doc, it wins. Update it at the end of each session. Do not run git commands unless Adam asks (the permission lasts until the session ends), and never add Claude as a co-author.

Check after a code change (same as CI): compile both sketches with `arduino-cli compile` (path and boards in `docs/STATUS.md` and `.github/workflows/compile.yml`).

## Before you work

Read all the Markdown files of this repo, and `docs/adr/`. `docs/adr/0001-project-baseline.md` must have Status "Accepted" before you build. While it is "Proposed", work only on the ADR, research and questions with Adam.

## Tracker

At the end of a session, also update this project's row and section in `F:\workspace\REPO-TODO.md` (the list of all of Adam's projects), so it agrees with `docs/STATUS.md`.
