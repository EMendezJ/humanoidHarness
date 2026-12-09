# Issue tracker: GitHub

Work items live as GitHub issues in EMendezJ/humanoidHarness. Use the `gh` CLI for all operations; it infers
the repo from `git remote -v` inside a clone.

## Order and state

`docs/ROADMAP.md` sets the order of work and holds each task's completion criterion. Issues hold the state:
open, assigned, closed. Each roadmap task maps to one issue whose title starts with the task id
(for example `3.3: Memory and verified skills`). Close an issue only when its completion criterion is met, and
say in the closing comment how it was checked.

## Conventions

- Create an issue: `gh issue create --title "..." --body "..."`. Use a heredoc for multi-line bodies.
- Read an issue: `gh issue view <number> --json number,title,body,labels,comments`.
- List issues: `gh issue list --state open --json number,title,body,labels,comments --jq '[.[] | {number, title, body, labels: [.labels[].name], comments: [.comments[].body]}]'` with `--label` and `--state` filters.
- Make an issue a sub-issue of a parent: `gh issue create --parent <parent> ...`, or
  `gh issue edit <parent> --add-sub-issue <child>` afterwards.
- Comment on an issue: `gh issue comment <number> --body "..."`
- Apply or remove labels: `gh issue edit <number> --add-label "..."` / `--remove-label "..."`
- Close: `gh issue close <number> --comment "..."`

## Pull requests as a triage surface

PRs as a request surface: no.

## When a skill says "publish to the issue tracker"

Create a GitHub issue.

## When a skill says "fetch the relevant ticket"

Read it as in "Read an issue" above.
